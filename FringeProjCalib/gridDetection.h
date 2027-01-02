/* ********************************************************************
    Plugin "FringeProjCalib" for itom software
    URL: http://www.uni-stuttgart.de/ito
    Copyright (C) 2016, Institut für Technische Optik (ITO),
    Universität Stuttgart, Germany

    This file is part of a plugin for the measurement software itom.

    This itom-plugin is free software; you can redistribute it and/or modify it
    under the terms of the GNU Library General Public Licence as published by
    the Free Software Foundation; either version 2 of the Licence, or (at
    your option) any later version.

    itom and its plugins are distributed in the hope that it will be useful, but
    WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU Library
    General Public Licence for more details.

    You should have received a copy of the GNU Library General Public License
    along with itom. If not, see <http://www.gnu.org/licenses/>.
*********************************************************************** */

#ifndef GRIDDETECTION_H
#define GRIDDETECTION_H

/*
Detection of planar calibration targets. Only depends on OpenCV.

    1. detectRings / detectCorners: points of a target with rings or dots, or of a checkerboard, in an image
    2. numberGrid:                  position of every point in the grid, also if points are missing or wrong
    3. markersRings / markersBoard: origin and axes from three marked places that form an L
*/

#include <algorithm>
#include <climits>
#include <cmath>
#include <limits>
#include <map>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>

namespace gridDetection
{

typedef std::pair<int, int> Cell;

struct Point
{
    Point() : u(0.0), v(0.0), outer(0.0), inner(0.0), visible(1.0) {}
    double u, v;
    double outer, inner; // rings: area of the outer and the inner ellipse in pixels, 0: unknown
    cv::Point2d shift;     // rings: centre of the outer minus centre of the inner ellipse
    double visible;        // visible part of the edges
};

struct Grid
{
    std::map<Cell, int> cells; // position in the grid -> index of the point
    cv::Matx33d H;             // grid -> image
};

enum MarkerState
{
    markersFound,     //!< all three markers
    markersPartly,    //!< one marker is hidden, but the other two are unique
    markersAmbiguous, //!< several positions are possible
    markersNone
};

//-----------------------------------------------------------------------------------------------
inline cv::Point2d apply(const cv::Matx33d &H, double x, double y)
{
    const cv::Vec3d q = H * cv::Vec3d(x, y, 1.0);
    return cv::Point2d(q[0] / q[2], q[1] / q[2]);
}

//-----------------------------------------------------------------------------------------------
inline double median(std::vector<double> v)
{
    if (v.empty()) return 0.0;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

//-----------------------------------------------------------------------------------------------
//! bilinear interpolation, NaN outside of the image
inline double sample(const cv::Mat &img, double u, double v)
{
    if (!(u >= 0.0 && v >= 0.0 && u <= img.cols - 1 && v <= img.rows - 1)) return std::numeric_limits<double>::quiet_NaN();
    const int i = std::min((int)u, img.cols - 2), j = std::min((int)v, img.rows - 2);
    const double a = u - i, b = v - j;
    const float *p = img.ptr<float>(j), *q = img.ptr<float>(j + 1);
    return (1.0 - b) * ((1.0 - a) * p[i] + a * p[i + 1]) + b * ((1.0 - a) * q[i] + a * q[i + 1]);
}

//-----------------------------------------------------------------------------------------------
/*!
Edge of an ellipse with subpixel accuracy. On rays from the centre, the position is searched where the
intensity is the mean of both sides. side = 1: bright outside, -1: bright inside.
Returns false if less than 80 % of the edge fits to an ellipse, e.g. if it is partly hidden.
visible is reduced to the part of the edge that fits.
*/
inline bool refineEllipse(const cv::Mat &img, const cv::RotatedRect &start, double lo, double hi, int side, cv::RotatedRect &result, double &visible)
{
    enum { N = 48 };
    std::vector<cv::Point2f> edge;
    const double c = std::cos(start.angle * CV_PI / 180.0), s = std::sin(start.angle * CV_PI / 180.0);
    for (int n = 0; n < N; ++n)
    {
        const double a = 2.0 * CV_PI * n / N, x = 0.5 * start.size.width * std::cos(a), y = 0.5 * start.size.height * std::sin(a);
        const double dx = c * x - s * y, dy = s * x + c * y, r = std::sqrt(dx * dx + dy * dy);
        const int steps = std::max(6, (int)std::ceil((hi - lo) * r * 3.0));
        std::vector<double> val(steps + 1);
        double mn = std::numeric_limits<double>::max(), mx = -mn;
        bool ok = true;
        for (int i = 0; i <= steps; ++i)
        {
            const double f = lo + (hi - lo) * i / steps;
            val[i] = side * sample(img, start.center.x + f * dx, start.center.y + f * dy);
            ok = ok && val[i] == val[i];
            mn = std::min(mn, val[i]);
            mx = std::max(mx, val[i]);
        }
        if (!ok || !(mx > mn)) continue;
        const double level = 0.5 * (mn + mx);
        double best = -1.0;
        for (int i = 0; i < steps; ++i)
        {
            if (val[i] < level && val[i + 1] >= level)
            {
                const double f = lo + (hi - lo) * (i + (level - val[i]) / (val[i + 1] - val[i])) / steps;
                if (best < 0.0 || std::abs(f - 1.0) < std::abs(best - 1.0)) best = f;
            }
        }
        if (best > 0.0) edge.push_back(cv::Point2f((float)(start.center.x + best * dx), (float)(start.center.y + best * dy)));
    }
    for (int round = 0; round < 3; ++round)
    {
        if (edge.size() < N * 8 / 10) return false;
        result = cv::fitEllipse(edge);
        if (!(result.size.width > 1.0f) || !(result.size.height > 1.0f)) return false;
        // distance of the points to the ellipse in pixels
        const double ca = std::cos(result.angle * CV_PI / 180.0), sa = std::sin(result.angle * CV_PI / 180.0);
        std::vector<double> e;
        for (size_t i = 0; i < edge.size(); ++i)
        {
            const double dx = edge[i].x - result.center.x, dy = edge[i].y - result.center.y;
            const double x = (ca * dx + sa * dy) / (0.5 * result.size.width), y = (-sa * dx + ca * dy) / (0.5 * result.size.height);
            e.push_back(std::abs(std::sqrt(x * x + y * y) - 1.0) * std::sqrt(dx * dx + dy * dy));
        }
        const double limit = std::max(0.25, 4.0 * median(e));
        if (limit > 2.0) return false;
        std::vector<cv::Point2f> keep;
        for (size_t i = 0; i < edge.size(); ++i)
        {
            if (e[i] <= limit) keep.push_back(edge[i]);
        }
        visible = std::min(visible, (double)keep.size() / N);
        if (keep.size() == edge.size()) return true;
        edge.swap(keep);
    }
    return edge.size() >= N * 8 / 10;
}

//-----------------------------------------------------------------------------------------------
//! area, if the contour is an ellipse, else 0
inline double ellipseArea(const std::vector<cv::Point> &contour, cv::RotatedRect &box)
{
    if (contour.size() < 8) return 0.0;
    const double area = cv::contourArea(contour);
    if (area < 9.0) return 0.0;
    box = cv::fitEllipse(contour);
    const double a = box.size.width, b = box.size.height, full = 0.25 * CV_PI * a * b;
    if (!(std::min(a, b) > 0.2 * std::max(a, b))) return 0.0;
    // the contour runs through the centres of the border pixels, so it is half a pixel too small
    const double tol = 0.08 * full + 0.25 * CV_PI * (a + b) * 0.5;
    return std::abs(area - full) < tol ? full : 0.0;
}

//-----------------------------------------------------------------------------------------------
/*!
Discards incomplete rings. An object that touches a ring hides a part of an edge, or it pulls one of the two
ellipses to the side although both look complete. The centre would be wrong in both cases.
*/
inline void discardIncomplete(std::vector<Point> &points)
{
    std::vector<double> sx, sy, dev;
    for (size_t i = 0; i < points.size(); ++i)
    {
        sx.push_back(points[i].shift.x);
        sy.push_back(points[i].shift.y);
    }
    const cv::Point2d shift(median(sx), median(sy));
    for (size_t i = 0; i < points.size(); ++i) dev.push_back(cv::norm(points[i].shift - shift));
    const double limit = std::max(0.1, 4.0 * median(dev));

    std::vector<Point> good;
    for (size_t i = 0; i < points.size(); ++i)
    {
        if (points[i].visible >= 0.95 && dev[i] <= limit) good.push_back(points[i]);
    }
    points.swap(good);
}

//-----------------------------------------------------------------------------------------------
//! dark rings (or dots, if the target has no rings) in an image (CV_32F)
inline void detectRings(const cv::Mat &img, std::vector<Point> &points)
{
    double mn, mx;
    cv::minMaxLoc(img, &mn, &mx);
    cv::Mat img8;
    img.convertTo(img8, CV_8U, 255.0 / std::max(1.0e-12, mx - mn), -255.0 * mn / std::max(1.0e-12, mx - mn));

    std::vector<Point> bestRings, bestDots;
    const int dim = std::min(img.cols, img.rows);
    for (int pass = 0; pass < 3; ++pass)
    {
        // local threshold, since the illumination is usually uneven
        cv::Mat mask, mean, low;
        const int block = (dim / (pass == 0 ? 10 : (pass == 1 ? 20 : 5))) | 1;
        cv::blur(img, mean, cv::Size(block, block));
        low = mean * 0.92 - img - 0.01 * (mx - mn);
        mask = low > 0.0;

        std::vector<std::vector<cv::Point> > contours;
        std::vector<cv::Vec4i> tree;
        cv::findContours(mask, contours, tree, cv::RETR_CCOMP, cv::CHAIN_APPROX_NONE);
        std::vector<Point> rings, dots;
        for (size_t n = 0; n < contours.size(); ++n)
        {
            if (tree[n][3] >= 0) continue; // is a hole
            const cv::Rect r = cv::boundingRect(contours[n]);
            if (r.x < 2 || r.y < 2 || r.x + r.width > img.cols - 2 || r.y + r.height > img.rows - 2) continue; // cut by the border
            if (r.width > dim / 3 || r.height > dim / 3) continue;
            cv::RotatedRect outer, inner, box;
            const double area = ellipseArea(contours[n], outer);
            if (area <= 0.0) continue;

            double areaIn = 0.0, holes = 0.0;
            for (int h = tree[n][2]; h >= 0; h = tree[h][0])
            {
                const double a = cv::contourArea(contours[h]);
                holes += a;
                const double e = ellipseArea(contours[h], box);
                if (e > areaIn)
                {
                    areaIn = e;
                    inner = box;
                }
            }
            Point p;
            cv::RotatedRect fine, fineIn;
            if (areaIn > 0.05 * area && areaIn < 0.9 * area)
            {
                const double size = std::min(outer.size.width, outer.size.height);
                if (cv::norm(outer.center - inner.center) > 0.12 * size + 0.5) continue;
                // the search for an edge ends in the middle of the black ring
                const double ratio = std::sqrt(areaIn / area), wall = 1.0 - ratio;
                if (!refineEllipse(img, outer, 1.0 - 0.5 * wall, 1.0 + std::min(0.5 * wall + 1.0 / size, 0.35), 1, fine, p.visible)) continue;
                if (!refineEllipse(img, inner, 0.4, 1.0 + 0.5 * wall / ratio, -1, fineIn, p.visible)) continue;
                if (cv::norm(fine.center - fineIn.center) > 0.05 * size + 0.3) continue;
                p.u = 0.5 * (fine.center.x + fineIn.center.x);
                p.v = 0.5 * (fine.center.y + fineIn.center.y);
                p.outer = 0.25 * CV_PI * fine.size.area();
                p.inner = 0.25 * CV_PI * fineIn.size.area();
                p.shift = cv::Point2d(fine.center.x - fineIn.center.x, fine.center.y - fineIn.center.y);
                rings.push_back(p);
            }
            else if (holes < 0.02 * area)
            {
                if (!refineEllipse(img, outer, 0.5, 1.4, 1, fine, p.visible)) continue;
                p.u = fine.center.x;
                p.v = fine.center.y;
                p.outer = 0.25 * CV_PI * fine.size.area();
                dots.push_back(p);
            }
        }
        if (rings.size() > bestRings.size()) bestRings = rings;
        if (dots.size() > bestDots.size()) bestDots = dots;
    }
    points = (bestRings.size() >= 9 || bestRings.size() >= bestDots.size()) ? bestRings : bestDots;
    discardIncomplete(points);
}

//-----------------------------------------------------------------------------------------------
//! inner corners of a checkerboard in an image (CV_32F)
inline void detectCorners(const cv::Mat &img, std::vector<Point> &points)
{
    points.clear();
    // corners are saddle points of the intensity, the determinant of the second derivatives is negative
    cv::Mat g, xx, yy, xy, S, D;
    cv::GaussianBlur(img, g, cv::Size(0, 0), std::max(1.5, std::min(img.cols, img.rows) / 320.0));
    cv::Sobel(g, xx, CV_32F, 2, 0, 3);
    cv::Sobel(g, yy, CV_32F, 0, 2, 3);
    cv::Sobel(g, xy, CV_32F, 1, 1, 3);
    S = xy.mul(xy) - xx.mul(yy);
    const int win = std::max(3, std::min(img.cols, img.rows) / 120);
    cv::dilate(S, D, cv::Mat::ones(2 * win + 1, 2 * win + 1, CV_8U));

    std::vector<std::pair<float, cv::Point> > cand;
    for (int y = win; y < S.rows - win; ++y)
    {
        const float *s = S.ptr<float>(y), *d = D.ptr<float>(y);
        for (int x = win; x < S.cols - win; ++x)
        {
            if (s[x] > 0.0f && s[x] == d[x]) cand.push_back(std::make_pair(s[x], cv::Point(x, y)));
        }
    }
    if (cand.size() < 9) return;
    std::sort(cand.begin(), cand.end(), [](const std::pair<float, cv::Point> &a, const std::pair<float, cv::Point> &b) { return a.first > b.first; });
    const float limit = 0.03f * cand[std::min<size_t>(20, cand.size() / 2)].first;

    std::vector<cv::Point2f> corners;
    const double r = win + 2.0;
    for (size_t n = 0; n < cand.size() && cand[n].first > limit && corners.size() < 5000; ++n)
    {
        // on a circle around the corner, opposite sides are equal and the sides between are different
        enum { N = 32 };
        double val[N], mean = 0.0;
        bool ok = true;
        for (int i = 0; i < N; ++i)
        {
            val[i] = sample(g, cand[n].second.x + r * std::cos(2.0 * CV_PI * i / N), cand[n].second.y + r * std::sin(2.0 * CV_PI * i / N));
            ok = ok && val[i] == val[i];
            mean += val[i] / N;
        }
        if (!ok) continue;
        double same = 0.0, var = 0.0;
        int changes = 0;
        for (int i = 0; i < N; ++i)
        {
            same += (val[i] - mean) * (val[(i + N / 2) % N] - mean);
            var += (val[i] - mean) * (val[i] - mean);
            changes += (val[i] > mean) != (val[(i + 1) % N] > mean);
        }
        if (changes != 4 || same < 0.7 * var) continue;
        corners.push_back(cv::Point2f((float)cand[n].second.x, (float)cand[n].second.y));
    }
    if (corners.empty()) return;
    const std::vector<cv::Point2f> first = corners;
    cv::cornerSubPix(img, corners, cv::Size(win + 1, win + 1), cv::Size(-1, -1), cv::TermCriteria(cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 50, 1.0e-3));
    for (size_t n = 0; n < corners.size(); ++n)
    {
        if (cv::norm(corners[n] - first[n]) > win + 1.0) continue;
        Point p;
        p.u = corners[n].x;
        p.v = corners[n].y;
        points.push_back(p);
    }
}

//-----------------------------------------------------------------------------------------------
//! numbers the points of a planar regular grid, see numberGrid
class Numbering
{
public:
    Numbering(const std::vector<Point> &p) : m_p(p), m_n((int)p.size()) {}

    bool run(Grid &grid)
    {
        if (m_n < 6) return false;
        // start in the middle, where the distortion is lowest. Wrong starts only find a part of the points.
        cv::Point2d c(0.0, 0.0);
        for (int i = 0; i < m_n; ++i) c += pt(i) * (1.0 / m_n);
        std::vector<std::pair<double, int> > order;
        for (int i = 0; i < m_n; ++i) order.push_back(std::make_pair(cv::norm(pt(i) - c), i));
        std::sort(order.begin(), order.end());

        double best = 0.0;
        const int seeds = std::min(m_n, 24);
        for (int s = 0; s < seeds; ++s)
        {
            const int i = order[(size_t)s * (size_t)std::max(1, m_n / (2 * seeds)) ].second;
            std::vector<std::pair<double, int> > next;
            for (int j = 0; j < m_n; ++j)
            {
                if (j != i) next.push_back(std::make_pair(cv::norm(pt(j) - pt(i)), j));
            }
            std::sort(next.begin(), next.end());
            if (next.size() > 10) next.resize(10);

            std::vector<std::pair<double, Cell> > pairs;
            for (size_t a = 0; a < next.size(); ++a)
            {
                for (size_t b = a + 1; b < next.size(); ++b)
                {
                    const cv::Point2d da = pt(next[a].second) - pt(i), db = pt(next[b].second) - pt(i);
                    const double la = next[a].first, lb = next[b].first;
                    if (std::abs(da.cross(db)) < 0.35 * la * lb || lb > 4.0 * la) continue;
                    pairs.push_back(std::make_pair(la + lb, Cell(next[a].second, next[b].second)));
                }
            }
            std::sort(pairs.begin(), pairs.end());
            for (size_t k = 0; k < pairs.size() && k < 5; ++k)
            {
                std::map<Cell, int> cells;
                grow(i, pairs[k].second.first, pairs[k].second.second, cells);
                const double fill = straighten(cells);
                const double score = cells.size() * std::sqrt(fill);
                if (cells.size() >= 6 && score > best)
                {
                    best = score;
                    m_cells = cells;
                }
            }
            if (best > 0.93 * m_n) break;
        }
        if (m_cells.size() < 6 || !homography(m_cells, grid.H)) return false;
        for (int round = 0; round < 3; ++round)
        {
            extend(grid.H);
            clean(grid.H);
            trim();
            if (m_cells.size() < 6 || !homography(m_cells, grid.H)) return false;
        }
        grid.cells = m_cells;
        return true;
    }

private:
    cv::Point2d pt(int i) const { return cv::Point2d(m_p[i].u, m_p[i].v); }

    //! nearest point, -1 if it is not inside the radius
    int nearest(const cv::Point2d &q, double radius) const
    {
        int idx = -1;
        double best = radius;
        for (int i = 0; i < m_n; ++i)
        {
            const double d = cv::norm(pt(i) - q);
            if (d < best)
            {
                best = d;
                idx = i;
            }
        }
        return idx;
    }

    //! expected position of a cell and size of the cell from the numbered points around it
    bool predict(const std::map<Cell, int> &cells, const Cell &c, cv::Point2d &q, double &size) const
    {
        // affine map, weighted with the distance: q = (a0 + a1 * i + a2 * j, ...)
        cv::Matx33d N = cv::Matx33d::zeros();
        cv::Matx<double, 3, 2> r = cv::Matx<double, 3, 2>::zeros();
        int num = 0;
        for (int w = 2; w <= 4 && num < 3; w += 2)
        {
            N = cv::Matx33d::zeros();
            r = cv::Matx<double, 3, 2>::zeros();
            num = 0;
            for (int i = -w; i <= w; ++i)
            {
                for (int j = -w; j <= w; ++j)
                {
                    const std::map<Cell, int>::const_iterator it = cells.find(Cell(c.first + i, c.second + j));
                    if (it == cells.end()) continue;
                    const double d2 = i * i + j * j, weight = 1.0 / (d2 * d2 + 0.01);
                    const cv::Vec3d a(1.0, i, j);
                    const cv::Point2d p = pt(it->second);
                    N += weight * (a * a.t());
                    for (int k = 0; k < 3; ++k)
                    {
                        r(k, 0) += weight * a[k] * p.x;
                        r(k, 1) += weight * a[k] * p.y;
                    }
                    ++num;
                }
            }
            if (num >= 3 && cv::determinant(N) < 1.0e-9 * N(0, 0) * N(1, 1) * N(2, 2)) num = 0; // all on one line
        }
        if (num < 3) return false;
        const cv::Matx<double, 3, 2> x = N.inv() * r;
        q = cv::Point2d(x(0, 0), x(0, 1));
        size = std::min(std::sqrt(x(1, 0) * x(1, 0) + x(1, 1) * x(1, 1)), std::sqrt(x(2, 0) * x(2, 0) + x(2, 1) * x(2, 1)));
        return size > 0.0;
    }

    void grow(int o, int a, int b, std::map<Cell, int> &cells) const
    {
        std::vector<bool> used(m_n, false);
        std::vector<Cell> queue;
        cells[Cell(0, 0)] = o;
        cells[Cell(1, 0)] = a;
        cells[Cell(0, 1)] = b;
        used[o] = used[a] = used[b] = true;
        queue.push_back(Cell(0, 0));
        queue.push_back(Cell(1, 0));
        queue.push_back(Cell(0, 1));
        for (size_t n = 0; n < queue.size(); ++n)
        {
            const Cell c = queue[n];
            static const int d[8][2] = { { 1, 0 }, { -1, 0 }, { 0, 1 }, { 0, -1 }, { 2, 0 }, { -2, 0 }, { 0, 2 }, { 0, -2 } };
            for (int k = 0; k < 8; ++k)
            {
                const Cell t(c.first + d[k][0], c.second + d[k][1]);
                if (cells.find(t) != cells.end()) continue;
                // a gap is only crossed if there is no point in between and the grid is already known well
                if (k >= 4 && (cells.size() < 9 || cells.find(Cell(c.first + d[k][0] / 2, c.second + d[k][1] / 2)) != cells.end())) continue;
                cv::Point2d q;
                double size;
                if (!predict(cells, t, q, size)) continue;
                const int i = nearest(q, 0.27 * size);
                if (i < 0 || used[i]) continue;
                cells[t] = i;
                used[i] = true;
                queue.push_back(t);
            }
        }
    }

    /*!
    The same points can also be numbered with one axis along a diagonal. The right axes are those
    whose bounding rectangle is filled best. Returns the filled part of the rectangle.
    */
    static double straighten(std::map<Cell, int> &cells)
    {
        double best = 0.0;
        int m[4] = { 1, 0, 0, 1 };
        for (int a = -2; a <= 2; ++a) for (int b = -2; b <= 2; ++b) for (int c = -2; c <= 2; ++c) for (int d = -2; d <= 2; ++d)
        {
            if (std::abs(a * d - b * c) != 1) continue;
            int lo[2] = { INT_MAX, INT_MAX }, hi[2] = { INT_MIN, INT_MIN };
            for (std::map<Cell, int>::const_iterator it = cells.begin(); it != cells.end(); ++it)
            {
                const int q[2] = { a * it->first.first + b * it->first.second, c * it->first.first + d * it->first.second };
                for (int k = 0; k < 2; ++k)
                {
                    lo[k] = std::min(lo[k], q[k]);
                    hi[k] = std::max(hi[k], q[k]);
                }
            }
            double fill = cells.size() / ((hi[0] - lo[0] + 1.0) * (hi[1] - lo[1] + 1.0));
            if (a == 1 && d == 1 && b == 0 && c == 0) fill *= 1.0 + 1.0e-9; // keep it if equal
            if (fill > best)
            {
                best = fill;
                m[0] = a; m[1] = b; m[2] = c; m[3] = d;
            }
        }
        std::map<Cell, int> out;
        for (std::map<Cell, int>::const_iterator it = cells.begin(); it != cells.end(); ++it)
        {
            out[Cell(m[0] * it->first.first + m[1] * it->first.second, m[2] * it->first.first + m[3] * it->first.second)] = it->second;
        }
        cells.swap(out);
        return best;
    }

    bool homography(const std::map<Cell, int> &cells, cv::Matx33d &H) const
    {
        std::vector<cv::Point2d> a, b;
        std::vector<double> size;
        for (std::map<Cell, int>::const_iterator it = cells.begin(); it != cells.end(); ++it)
        {
            a.push_back(cv::Point2d(it->first.first, it->first.second));
            b.push_back(pt(it->second));
            const std::map<Cell, int>::const_iterator n = cells.find(Cell(it->first.first + 1, it->first.second));
            if (n != cells.end()) size.push_back(cv::norm(pt(n->second) - b.back()));
        }
        const double limit = std::max(1.0, 0.25 * median(size));
        const cv::Mat h = cv::findHomography(cv::Mat(a), cv::Mat(b), cv::RANSAC, limit);
        if (h.empty()) return false;
        H = cv::Matx33d((const double *)h.ptr<double>(0));
        return true;
    }

    //! adds points behind larger gaps. The deviation from the homography (distortion) is taken from numbered points nearby.
    void extend(const cv::Matx33d &H)
    {
        const cv::Matx33d I = H.inv();
        std::vector<bool> used(m_n, false);
        for (std::map<Cell, int>::const_iterator it = m_cells.begin(); it != m_cells.end(); ++it) used[it->second] = true;
        std::map<Cell, std::pair<double, int> > found;
        for (int i = 0; i < m_n; ++i)
        {
            if (used[i]) continue;
            const cv::Point2d g = apply(I, m_p[i].u, m_p[i].v) - deviation(I, m_p[i], -1);
            const Cell c(cvRound(g.x), cvRound(g.y));
            const double e = std::max(std::abs(g.x - c.first), std::abs(g.y - c.second));
            if (e > 0.2 || m_cells.find(c) != m_cells.end()) continue;
            if (found.find(c) == found.end() || e < found[c].first) found[c] = std::make_pair(e, i);
        }
        for (std::map<Cell, std::pair<double, int> >::const_iterator it = found.begin(); it != found.end(); ++it) m_cells[it->first] = it->second.second;
    }

    //! median deviation (in cells) between homography and grid of the numbered points next to p
    cv::Point2d deviation(const cv::Matx33d &I, const Point &p, int without) const
    {
        std::vector<std::pair<double, Cell> > d;
        for (std::map<Cell, int>::const_iterator it = m_cells.begin(); it != m_cells.end(); ++it)
        {
            if (it->second != without) d.push_back(std::make_pair(cv::norm(pt(it->second) - cv::Point2d(p.u, p.v)), it->first));
        }
        const size_t n = std::min<size_t>(8, d.size());
        std::partial_sort(d.begin(), d.begin() + n, d.end());
        std::vector<double> x, y;
        for (size_t i = 0; i < n; ++i)
        {
            const int idx = m_cells.find(d[i].second)->second;
            const cv::Point2d g = apply(I, m_p[idx].u, m_p[idx].v);
            x.push_back(g.x - d[i].second.first);
            y.push_back(g.y - d[i].second.second);
        }
        return cv::Point2d(median(x), median(y));
    }

    //! removes false detections, they do not fit to the points around them
    void clean(const cv::Matx33d &H)
    {
        const cv::Matx33d I = H.inv();
        std::vector<std::pair<double, Cell> > e;
        std::vector<double> all;
        for (std::map<Cell, int>::const_iterator it = m_cells.begin(); it != m_cells.end(); ++it)
        {
            const Point &p = m_p[it->second];
            const cv::Point2d g = apply(I, p.u, p.v) - deviation(I, p, it->second);
            e.push_back(std::make_pair(std::max(std::abs(g.x - it->first.first), std::abs(g.y - it->first.second)), it->first));
            all.push_back(e.back().first);
        }
        const double limit = std::min(0.2, std::max(0.065, 6.0 * median(all)));
        for (size_t i = 0; i < e.size(); ++i)
        {
            if (e[i].first > limit) m_cells.erase(e[i].second);
        }
    }

    //! removes what only happens to lie on the extended grid: small groups far from the rest, and nearly empty outer lines
    void trim()
    {
        std::map<Cell, int> group;
        std::vector<int> size;
        for (std::map<Cell, int>::const_iterator it = m_cells.begin(); it != m_cells.end(); ++it)
        {
            if (group.count(it->first)) continue;
            std::vector<Cell> todo(1, it->first);
            group[it->first] = (int)size.size();
            size.push_back(0);
            while (!todo.empty())
            {
                const Cell c = todo.back();
                todo.pop_back();
                ++size.back();
                for (int i = -2; i <= 2; ++i)
                {
                    for (int j = -2; j <= 2; ++j)
                    {
                        const Cell n(c.first + i, c.second + j);
                        if (!m_cells.count(n) || group.count(n)) continue;
                        group[n] = (int)size.size() - 1;
                        todo.push_back(n);
                    }
                }
            }
        }
        if (size.empty()) return;
        const int largest = *std::max_element(size.begin(), size.end());
        for (std::map<Cell, int>::const_iterator it = group.begin(); it != group.end(); ++it)
        {
            if (size[it->second] < std::min(6.0, 0.1 * largest)) m_cells.erase(it->first);
        }

        for (bool changed = true; changed;)
        {
            changed = false;
            for (int axis = 0; axis < 2; ++axis)
            {
                std::map<int, int> lines;
                for (std::map<Cell, int>::const_iterator it = m_cells.begin(); it != m_cells.end(); ++it) ++lines[axis ? it->first.second : it->first.first];
                if (lines.size() < 4) continue;
                std::vector<double> counts;
                for (std::map<int, int>::const_iterator it = lines.begin(); it != lines.end(); ++it) counts.push_back(it->second);
                const int ends[2] = { lines.begin()->first, lines.rbegin()->first };
                for (int k = 0; k < 2; ++k)
                {
                    if (lines[ends[k]] > 0.12 * median(counts)) continue;
                    for (std::map<Cell, int>::iterator it = m_cells.begin(); it != m_cells.end();)
                    {
                        if ((axis ? it->first.second : it->first.first) == ends[k]) m_cells.erase(it++);
                        else ++it;
                    }
                    changed = true;
                }
            }
        }
    }

    const std::vector<Point> &m_p;
    int m_n;
    std::map<Cell, int> m_cells;
};

//-----------------------------------------------------------------------------------------------
//! position of every point in the grid. Origin and direction of the axes are arbitrary. False if no grid was found
inline bool numberGrid(const std::vector<Point> &points, Grid &grid)
{
    return Numbering(points).run(grid);
}

//-----------------------------------------------------------------------------------------------
/*!
Origin and axes from three places marked by the user: a point on the y-axis, the origin and a point on the x-axis.
There does not have to be a detected point at these places. Returns false if they do not fit to the directions of the grid.
*/
inline bool axesFromMarks(const std::vector<Point> &points, const Grid &grid, const cv::Point2d marks[3], Cell &origin, Cell &ax, Cell &ay)
{
    const cv::Matx33d I = grid.H.inv();
    cv::Point2d g[3];
    for (int k = 0; k < 3; ++k)
    {
        g[k] = apply(I, marks[k].x, marks[k].y);
        // correct the distortion with the closest numbered point
        double best = std::numeric_limits<double>::max();
        cv::Point2d shift(0.0, 0.0);
        for (std::map<Cell, int>::const_iterator it = grid.cells.begin(); it != grid.cells.end(); ++it)
        {
            const Point &p = points[it->second];
            const double d = cv::norm(cv::Point2d(p.u, p.v) - marks[k]);
            if (d < best)
            {
                best = d;
                shift = apply(I, p.u, p.v) - cv::Point2d(it->first.first, it->first.second);
            }
        }
        g[k] -= shift;
    }
    origin = Cell(cvRound(g[1].x), cvRound(g[1].y));
    if (std::max(std::abs(g[1].x - origin.first), std::abs(g[1].y - origin.second)) > 0.4) return false;
    Cell *axes[2] = { &ay, &ax };
    for (int k = 0; k < 2; ++k)
    {
        const cv::Point2d d = g[2 * k] - cv::Point2d(origin.first, origin.second);
        const double large = std::max(std::abs(d.x), std::abs(d.y)), small = std::min(std::abs(d.x), std::abs(d.y));
        if (large < 0.3 || small > 0.35 * large) return false;
        const bool x = std::abs(d.x) > std::abs(d.y);
        *axes[k] = Cell(x ? (d.x > 0.0 ? 1 : -1) : 0, x ? 0 : (d.y > 0.0 ? 1 : -1));
    }
    return ax.first * ay.first + ax.second * ay.second == 0;
}

//-----------------------------------------------------------------------------------------------
//! area of one cell of the grid in pixels
inline double cellArea(const cv::Matx33d &H, double x, double y)
{
    const double h = 1.0e-3;
    const cv::Point2d a = apply(H, x + h, y) - apply(H, x - h, y), b = apply(H, x, y + h) - apply(H, x, y - h);
    return std::abs(a.cross(b)) / (4.0 * h * h);
}

//-----------------------------------------------------------------------------------------------
/*!
Searches three marked cells that form an L: the origin and one cell in the same distance (1 to 4) on each axis.
feature: cell -> how different is it from the normal ones, as a vector divided by the usual scatter.
origin: cell of the origin, ax, ay: direction of the axes. Seen in the image, y is left of x (counter-clockwise).
If a marker is hidden (the cell has no feature), the other two are enough if there is only one possible L.
*/
inline MarkerState findL(const std::map<Cell, cv::Vec2d> &feature, const cv::Matx33d &H, Cell &origin, Cell &ax, Cell &ay)
{
    typedef std::map<Cell, cv::Vec2d>::const_iterator It;
    // Close to the border distortion and light make small differences. The markers differ much more, and all in the same way,
    // so that the second strongest one sets the scale (the strongest one could be a single damaged ring).
    double first = 0.0, second = 0.0;
    for (It it = feature.begin(); it != feature.end(); ++it)
    {
        const double f = cv::norm(it->second);
        if (f > first)
        {
            second = first;
            first = f;
        }
        else if (f > second)
        {
            second = f;
        }
    }
    const double limit = std::max(10.0, 0.4 * second);
    std::vector<It> strong;
    for (It it = feature.begin(); it != feature.end(); ++it)
    {
        if (cv::norm(it->second) > limit) strong.push_back(it);
    }
    if (strong.size() < 2 || strong.size() > std::max<size_t>(12, feature.size() / 4)) return markersNone;

    struct Candidate { double score; int count; Cell o, x, y; };
    std::vector<Candidate> cand;
    const cv::Point2d c0 = apply(H, 0.0, 0.0), c1 = apply(H, 1.0, 0.0) - c0, c2 = apply(H, 0.0, 1.0) - c0;
    const bool flip = c1.cross(c2) > 0.0; // the rows of an image count downwards

    std::map<Cell, bool> origins;
    for (size_t n = 0; n < strong.size(); ++n)
    {
        const Cell s = strong[n]->first;
        for (int l = 0; l <= 4; ++l)
        {
            origins[Cell(s.first + l, s.second)] = true;
            origins[Cell(s.first - l, s.second)] = true;
            origins[Cell(s.first, s.second + l)] = true;
            origins[Cell(s.first, s.second - l)] = true;
        }
    }
    static const int dir[4][2] = { { 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 } };
    for (std::map<Cell, bool>::const_iterator o = origins.begin(); o != origins.end(); ++o)
    {
        for (int k = 0; k < 4; ++k)
        {
            const int *dx = dir[k], *dy = dir[(k + (flip ? 3 : 1)) % 4];
            for (int l = 1; l <= 4; ++l)
            {
                const Cell c[3] = { o->first, Cell(o->first.first + l * dx[0], o->first.second + l * dx[1]), Cell(o->first.first + l * dy[0], o->first.second + l * dy[1]) };
                Candidate q = { std::numeric_limits<double>::max(), 0, c[0], Cell(dx[0], dx[1]), Cell(dy[0], dy[1]) };
                cv::Vec2d sum(0.0, 0.0);
                bool ok = true;
                for (int i = 0; i < 3 && ok; ++i)
                {
                    const It it = feature.find(c[i]);
                    if (it == feature.end()) continue; // hidden
                    const double f = cv::norm(it->second);
                    ok = f > limit && (q.count == 0 || sum.dot(it->second) > 0.7 * f * cv::norm(sum));
                    sum += it->second;
                    q.score = std::min(q.score, f);
                    ++q.count;
                }
                if (ok && q.count >= 2) cand.push_back(q);
            }
        }
    }
    // An L with three visible markers is better than one with a hidden marker
    const Candidate *best = NULL;
    for (size_t n = 0; n < cand.size(); ++n)
    {
        if (!best || cand[n].count > best->count || (cand[n].count == best->count && cand[n].score > best->score)) best = &cand[n];
    }
    if (!best) return markersNone;
    for (size_t n = 0; n < cand.size(); ++n)
    {
        if (&cand[n] != best && cand[n].count == best->count && cand[n].score > (best->count == 3 ? 0.6 : 0.3) * best->score) return markersAmbiguous;
    }
    origin = best->o;
    ax = best->x;
    ay = best->y;
    return best->count == 3 ? markersFound : markersPartly;
}

//-----------------------------------------------------------------------------------------------
//! place of a cell in the image, also if its point is missing (taken from the closest point, because of the distortion)
inline cv::Point2d cellPosition(const std::vector<Point> &points, const Grid &grid, const Cell &cell)
{
    cv::Point2d p = apply(grid.H, cell.first, cell.second), shift(0.0, 0.0);
    double best = std::numeric_limits<double>::max();
    for (std::map<Cell, int>::const_iterator it = grid.cells.begin(); it != grid.cells.end(); ++it)
    {
        const double d = std::hypot((double)(it->first.first - cell.first), (double)(it->first.second - cell.second));
        if (d < best)
        {
            best = d;
            shift = cv::Point2d(points[it->second].u, points[it->second].v) - apply(grid.H, it->first.first, it->first.second);
        }
    }
    return p + shift;
}

//-----------------------------------------------------------------------------------------------
//! axes without markers: x to the right and y up in the image, origin in the middle of the found points
inline void axesFromImage(const Grid &grid, Cell &origin, Cell &ax, Cell &ay)
{
    std::vector<double> x, y;
    for (std::map<Cell, int>::const_iterator it = grid.cells.begin(); it != grid.cells.end(); ++it)
    {
        x.push_back(it->first.first);
        y.push_back(it->first.second);
    }
    origin = Cell(cvRound(median(x)), cvRound(median(y)));
    const cv::Point2d c = apply(grid.H, origin.first, origin.second);
    static const int dir[4][2] = { { 1, 0 }, { 0, 1 }, { -1, 0 }, { 0, -1 } };
    double best = -2.0;
    for (int k = 0; k < 4; ++k)
    {
        const cv::Point2d d = apply(grid.H, origin.first + dir[k][0], origin.second + dir[k][1]) - c;
        const double right = d.x / cv::norm(d);
        if (right > best)
        {
            best = right;
            ax = Cell(dir[k][0], dir[k][1]);
        }
    }
    const cv::Point2d u = apply(grid.H, origin.first - ax.second, origin.second + ax.first) - c;
    ay = u.y < 0.0 ? Cell(-ax.second, ax.first) : Cell(ax.second, -ax.first);
}

//-----------------------------------------------------------------------------------------------
//! robust scatter around a smooth background: the feature is compared with the cells around it
inline std::map<Cell, cv::Vec2d> standardise(const std::map<Cell, cv::Vec2d> &value, double minScatter)
{
    std::map<Cell, cv::Vec2d> out;
    std::vector<double> dev[2];
    for (std::map<Cell, cv::Vec2d>::const_iterator it = value.begin(); it != value.end(); ++it)
    {
        std::vector<double> v[2];
        for (int w = 2; w <= 6 && v[0].size() < 12; w += 2)
        {
            v[0].clear();
            v[1].clear();
            for (int i = -w; i <= w; ++i)
            {
                for (int j = -w; j <= w; ++j)
                {
                    const std::map<Cell, cv::Vec2d>::const_iterator n = value.find(Cell(it->first.first + i, it->first.second + j));
                    if (n == value.end()) continue;
                    v[0].push_back(n->second[0]);
                    v[1].push_back(n->second[1]);
                }
            }
        }
        const cv::Vec2d d(it->second[0] - median(v[0]), it->second[1] - median(v[1]));
        out[it->first] = d;
        dev[0].push_back(std::abs(d[0]));
        dev[1].push_back(std::abs(d[1]));
    }
    const double s0 = std::max(minScatter, 1.48 * median(dev[0])), s1 = std::max(minScatter, 1.48 * median(dev[1]));
    for (std::map<Cell, cv::Vec2d>::iterator it = out.begin(); it != out.end(); ++it) it->second = cv::Vec2d(it->second[0] / s0, it->second[1] / s1);
    return out;
}

//-----------------------------------------------------------------------------------------------
//! three rings or dots with another diameter or thickness
inline MarkerState markersRings(const std::vector<Point> &points, const Grid &grid, Cell &origin, Cell &ax, Cell &ay)
{
    std::map<Cell, cv::Vec2d> value;
    for (std::map<Cell, int>::const_iterator it = grid.cells.begin(); it != grid.cells.end(); ++it)
    {
        const Point &p = points[it->second];
        if (!(p.outer > 0.0)) return markersNone;
        const double a = cellArea(grid.H, it->first.first, it->first.second);
        value[it->first] = cv::Vec2d(std::sqrt(p.outer / a), std::sqrt(p.inner / a));
    }
    return findL(standardise(value, 0.002), grid.H, origin, ax, ay);
}

//-----------------------------------------------------------------------------------------------
/*!
Checkerboard: three dots in the middle of squares. The origin is the corner of the square with the corner dot
that lies against both axes, so that the dot is at (0.5, 0.5).
*/
inline MarkerState markersBoard(const cv::Mat &img, const Grid &grid, Cell &origin, Cell &ax, Cell &ay)
{
    std::map<Cell, cv::Vec2d> value;
    std::vector<double> contrast;
    for (std::map<Cell, int>::const_iterator it = grid.cells.begin(); it != grid.cells.end(); ++it)
    {
        const double x = it->first.first + 0.5, y = it->first.second + 0.5;
        // centre of the square against the area around it
        double inside = 0.0, outside = 0.0;
        enum { N = 24 };
        for (int i = 0; i < N; ++i)
        {
            const double a = 2.0 * CV_PI * i / N;
            const cv::Point2d p = apply(grid.H, x + 0.05 * std::cos(a), y + 0.05 * std::sin(a)), q = apply(grid.H, x + 0.27 * std::cos(a), y + 0.27 * std::sin(a));
            inside += sample(img, p.x, p.y) / N;
            outside += sample(img, q.x, q.y) / N;
        }
        if (inside != inside || outside != outside) continue;
        value[it->first] = cv::Vec2d((inside - outside) / std::max(1.0e-9, std::abs(inside) + std::abs(outside)), 0.0);
    }
    const MarkerState state = findL(standardise(value, 0.02), grid.H, origin, ax, ay);
    // the cell is named by its corner with the smallest indices
    if (ax.first + ay.first < 0) ++origin.first;
    if (ax.second + ay.second < 0) ++origin.second;
    return state;
}

} // namespace gridDetection

#endif // GRIDDETECTION_H
