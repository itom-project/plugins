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

#ifndef RECTIFIEDSEARCH_H
#define RECTIFIEDSEARCH_H

/*
Reconstruction with rectified phase maps, only depends on OpenCV.

The undistorted phase maps of two devices are resampled such that corresponding points are in the same row
(like cv::stereoRectify). The image section follows from the search volume and not from the principal points, hence
this also works for projectors with a lens shift. For every pixel of the first device, ALL positions of the
row of the second device with the same phase are determined. Therefore ambiguous points can be
recognised. The points are finally interpolated on the regular (x, y) grid of the search volume.
*/

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <opencv2/core.hpp>

namespace rectifiedSearch
{

struct Device
{
    cv::Matx33d K, R;       //!< camera matrix, rotation world -> device
    cv::Vec3d t;            //!< translation world -> device
    const cv::Mat *phase;   //!< undistorted phase map, CV_64F

    cv::Vec3d center() const { return -1.0 * (R.t() * t); }
};

struct Volume
{
    double origin[3], inc[3]; //!< first point and step size in x, y, z
    int steps[3];
};

struct Settings
{
    double maxInterpolationDifference;  //!< phase jump, no interpolation
    double maxPhaseDifference;          //!< for the comparison with the third device
    double projectorWeight;             //!< influence of the third device
    bool checkReverse;                  //!< a point must also be unique if searched from device 2 to device 1
};

//! results on the (x, y) grid. difference, error: see reconstruct3Cams
struct Grid
{
    cv::Mat z, difference, error;

    explicit Grid(const Volume &v)
    {
        const cv::Scalar nan(std::numeric_limits<double>::quiet_NaN());
        z = cv::Mat(v.steps[1], v.steps[0], CV_64F, nan);
        difference = z.clone();
        error = z.clone();
    }
};

inline bool valid(const double value)
{
    return std::abs(value) <= std::numeric_limits<double>::max(); // false for NaN and infinity
}

//! bilinear interpolation, NaN outside, at invalid pixels and at phase jumps
inline double interpolate(const cv::Mat &m, const double u, const double v, const double maxDiff)
{
    if (!(u >= 0.0 && v >= 0.0 && u <= m.cols - 1 && v <= m.rows - 1))
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const int c = std::min((int)u, m.cols - 2), r = std::min((int)v, m.rows - 2);
    const double *a = m.ptr<double>(r) + c, *b = m.ptr<double>(r + 1) + c;
    const double fu = u - c, fv = v - r;
    if (!(std::abs(a[0] - b[1]) <= maxDiff && std::abs(a[1] - b[0]) <= maxDiff))
    {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return (a[0] * (1.0 - fu) + a[1] * fu) * (1.0 - fv) + (b[0] * (1.0 - fu) + b[1] * fu) * fv;
}

//! phase of a device at a point in world coordinates
inline double phaseAt(const Device &d, const cv::Vec3d &X, const double maxDiff)
{
    const cv::Vec3d q = d.K * (d.R * X + d.t);
    return q[2] > 0.0 ? interpolate(*d.phase, q[0] / q[2], q[1] / q[2], maxDiff) : std::numeric_limits<double>::quiet_NaN();
}

//! range of values of every block of a row. Blocks that cannot contain a phase are skipped in the search
struct RowIndex
{
    enum { blockSize = 24 };
    std::vector<double> lo, hi;

    void build(const double *row, const int cols)
    {
        const int blocks = (cols - 1 + blockSize - 1) / blockSize;
        lo.assign(blocks, std::numeric_limits<double>::infinity());
        hi.assign(blocks, -std::numeric_limits<double>::infinity());
        for (int k = 0; k < blocks; ++k)
        {
            // the last value of a block is also the first one of the next block
            const int end = std::min(cols - 1, (k + 1) * blockSize);
            for (int i = k * blockSize; i <= end; ++i)
            {
                // both are false for NaN
                if (row[i] < lo[k]) lo[k] = row[i];
                if (row[i] > hi[k]) hi[k] = row[i];
            }
        }
    }
};

//! all positions between first and last of a row with the given phase. Crossings within two pixels are caused by noise and joined.
inline void findPhase(const double *row, const RowIndex &index, int first, int last, const double phase, const double maxDiff, std::vector<double> &pos)
{
    pos.clear();
    int joined = 0;
    for (int i = first; i < last; ++i)
    {
        const int block = i / RowIndex::blockSize;
        if (!(phase >= index.lo[block] && phase <= index.hi[block]))
        {
            i = (block + 1) * RowIndex::blockSize - 1; // continue with the next block
            continue;
        }
        const double a = row[i] - phase, b = row[i + 1] - phase;
        // false for NaN, the second value is excluded to count a point only once
        if (((a <= 0.0 && b > 0.0) || (a >= 0.0 && b < 0.0)) && std::abs(b - a) <= maxDiff)
        {
            const double p = i + a / (a - b);
            if (!pos.empty() && p - pos.back() < 2.0)
            {
                pos.back() += (p - pos.back()) / (++joined);
            }
            else
            {
                pos.push_back(p);
                joined = 1;
            }
        }
    }
}

//-----------------------------------------------------------------------------------------------
//! interpolate one triangle of the measured surface on the (x, y) grid
inline void drawTriangle(const Volume &vol, const cv::Vec3d *X[3], const cv::Vec2d *Q[3], const double sign, Grid &grid)
{
    double gx[3], gy[3];
    for (int i = 0; i < 3; ++i)
    {
        gx[i] = ((*X[i])[0] - vol.origin[0]) / vol.inc[0];
        gy[i] = ((*X[i])[1] - vol.origin[1]) / vol.inc[1];
    }
    const double area = (gx[1] - gx[0]) * (gy[2] - gy[0]) - (gx[2] - gx[0]) * (gy[1] - gy[0]);
    if (!(std::abs(area) > 1.0e-12))
    {
        return;
    }
    const double x0 = std::max(0.0, std::ceil(std::min(gx[0], std::min(gx[1], gx[2])) - 1.0e-9));
    const double x1 = std::min(vol.steps[0] - 1.0, std::floor(std::max(gx[0], std::max(gx[1], gx[2])) + 1.0e-9));
    const double y0 = std::max(0.0, std::ceil(std::min(gy[0], std::min(gy[1], gy[2])) - 1.0e-9));
    const double y1 = std::min(vol.steps[1] - 1.0, std::floor(std::max(gy[0], std::max(gy[1], gy[2])) + 1.0e-9));

    for (double y = y0; y <= y1; y += 1.0)
    {
        for (double x = x0; x <= x1; x += 1.0)
        {
            const double w1 = ((x - gx[0]) * (gy[2] - gy[0]) - (gx[2] - gx[0]) * (y - gy[0])) / area;
            const double w2 = ((gx[1] - gx[0]) * (y - gy[0]) - (x - gx[0]) * (gy[1] - gy[0])) / area;
            const double w0 = 1.0 - w1 - w2;
            if (w0 < -1.0e-9 || w1 < -1.0e-9 || w2 < -1.0e-9)
            {
                continue;
            }
            const double z = w0 * (*X[0])[2] + w1 * (*X[1])[2] + w2 * (*X[2])[2];
            double &zGrid = grid.z.at<double>((int)y, (int)x);
            if (!valid(zGrid) || sign * z < sign * zGrid) // several surfaces above each other: the one next to the device
            {
                zGrid = z;
                grid.difference.at<double>((int)y, (int)x) = w0 * (*Q[0])[0] + w1 * (*Q[1])[0] + w2 * (*Q[2])[0];
                grid.error.at<double>((int)y, (int)x) = w0 * (*Q[0])[1] + w1 * (*Q[1])[1] + w2 * (*Q[2])[1];
            }
        }
    }
}

//-----------------------------------------------------------------------------------------------
//! reconstruct with devices d1 and d2, the optional third one (projector) selects the right point. Returns NULL if ok, else an error message
inline const char *reconstruct(const Device &d1, const Device &d2, const Device *third, const Volume &vol, const Settings &set, Grid &grid)
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Device *dev[2] = { &d1, &d2 };
    const cv::Vec3d c1 = d1.center(), c2 = d2.center();
    const double base = cv::norm(c2 - c1);

    cv::Vec3d corner[8], middle(0.0, 0.0, 0.0);
    double zLimit[2];
    for (int i = 0; i < 8; ++i)
    {
        for (int k = 0; k < 3; ++k) corner[i][k] = vol.origin[k] + ((i >> k) & 1) * vol.inc[k] * (vol.steps[k] - 1);
        middle += corner[i] * 0.125;
    }
    zLimit[0] = std::min(corner[0][2], corner[4][2]);
    zLimit[1] = std::max(corner[0][2], corner[4][2]);

    // common axes of the rectified devices: x along the base line, z towards the volume
    if (!(base > 0.0))
    {
        return "the devices must have different positions";
    }
    const cv::Vec3d ex = (c2 - c1) * (1.0 / base);
    cv::Vec3d ez = middle - 0.5 * (c1 + c2);
    ez *= 1.0 / cv::norm(ez);
    if (std::abs(ez.dot(ex)) > 0.95)
    {
        return "no rectification possible, the search volume is in line with the two devices";
    }
    ez -= ex * ez.dot(ex);
    ez *= 1.0 / cv::norm(ez);
    const cv::Vec3d ey = ez.cross(ex);
    const cv::Matx33d axes(ex[0], ex[1], ex[2], ey[0], ey[1], ey[2], ez[0], ez[1], ez[2]);
    const double f = 0.5 * (d1.K(0, 0) + d1.K(1, 1));

    // image section of both devices
    double depth[2] = { std::numeric_limits<double>::max(), 0.0 }, u[2][2], v[2] = { -1.0e9, 1.0e9 };
    for (int d = 0; d < 2; ++d)
    {
        const cv::Vec3d c = dev[d]->center();
        double lo[2] = { 1.0e9, 1.0e9 }, hi[2] = { -1.0e9, -1.0e9 }, ilo[2] = { 1.0e9, 1.0e9 }, ihi[2] = { -1.0e9, -1.0e9 };
        for (int i = 0; i < 8; ++i)
        {
            const cv::Vec3d q = axes * (corner[i] - c);
            if (!(q[2] > 1.0e-6 * base))
            {
                return "the search volume must be in front of the devices";
            }
            depth[0] = std::min(depth[0], q[2]);
            depth[1] = std::max(depth[1], q[2]);
            for (int k = 0; k < 2; ++k)
            {
                lo[k] = std::min(lo[k], f * q[k] / q[2]);
                hi[k] = std::max(hi[k], f * q[k] / q[2]);
            }
        }
        const cv::Matx33d back = axes * dev[d]->R.t() * dev[d]->K.inv();
        bool front = true;
        for (int i = 0; i < 4; ++i) // corners of the phase map
        {
            const cv::Vec3d q = back * cv::Vec3d((i & 1) * (dev[d]->phase->cols - 1.0), (i >> 1) * (dev[d]->phase->rows - 1.0), 1.0);
            front = front && q[2] > 0.0;
            for (int k = 0; k < 2; ++k)
            {
                ilo[k] = std::min(ilo[k], f * q[k] / q[2]);
                ihi[k] = std::max(ihi[k], f * q[k] / q[2]);
            }
        }
        for (int k = 0; k < 2 && front; ++k)
        {
            lo[k] = std::max(lo[k], ilo[k]);
            hi[k] = std::min(hi[k], ihi[k]);
        }
        u[d][0] = std::floor(lo[0]);
        u[d][1] = std::ceil(hi[0]);
        v[0] = std::max(v[0], std::floor(lo[1]));
        v[1] = std::min(v[1], std::ceil(hi[1]));
    }

    const double sizeV = v[1] - v[0] + 1.0, size1 = u[0][1] - u[0][0] + 1.0, size2 = u[1][1] - u[1][0] + 1.0;
    if (sizeV < 2.0 || size1 < 2.0 || size2 < 2.0)
    {
        return NULL; // the devices have no common image section in this volume, all points are NaN
    }
    if (sizeV * std::max(size1, size2) > 2.0e8)
    {
        return "the search volume is too large or too close to the devices for a rectification";
    }
    const int rows = (int)sizeV, cols[2] = { (int)size1, (int)size2 };

    // rectified phase maps
    cv::Mat phase[2];
    for (int d = 0; d < 2; ++d)
    {
        phase[d].create(rows, cols[d], CV_64F);
        const cv::Matx33d H = dev[d]->K * dev[d]->R * axes.t();
#ifdef USEOPENMP
        #pragma omp parallel for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
        {
            double *p = phase[d].ptr<double>(r);
            for (int c = 0; c < cols[d]; ++c)
            {
                const cv::Vec3d q = H * cv::Vec3d((u[d][0] + c) / f, (v[0] + r) / f, 1.0);
                p[c] = q[2] > 0.0 ? interpolate(*dev[d]->phase, q[0] / q[2], q[1] / q[2], set.maxInterpolationDifference) : nan;
            }
        }
    }

    // search in every row, x1 - x2 = f * base / depth
    const double dispMin = f * base / depth[1], dispMax = f * base / depth[0];
    cv::Mat points(rows, cols[0], CV_64FC3, cv::Scalar::all(nan)); // world coordinates
    cv::Mat quality(rows, cols[0], CV_64FC2, cv::Scalar::all(nan)); // difference, error
#ifdef USEOPENMP
    #pragma omp parallel for schedule(dynamic, 8)
#endif
    for (int r = 0; r < rows; ++r)
    {
        const double *p1 = phase[0].ptr<double>(r), *p2 = phase[1].ptr<double>(r);
        std::vector<double> found, reverse;
        RowIndex index1, index2;
        index1.build(p1, cols[0]);
        index2.build(p2, cols[1]);
        for (int c = 0; c < cols[0]; ++c)
        {
            if (!valid(p1[c]))
            {
                continue;
            }
            const double x1 = u[0][0] + c;
            const double from = std::max(0.0, std::floor(x1 - dispMax - u[1][0]));
            const double to = std::min(cols[1] - 1.0, std::ceil(x1 - dispMin - u[1][0]));
            if (!(from < to))
            {
                continue;
            }
            findPhase(p2, index2, (int)from, (int)to, p1[c], set.maxInterpolationDifference, found);
            if (found.empty() || (!third && found.size() > 1))
            {
                continue; // none or ambiguous
            }

            const cv::Vec3d ray = axes.t() * cv::Vec3d(x1 / f, (v[0] + r) / f, 1.0);
            double best = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < found.size(); ++i)
            {
                double disp = x1 - (u[1][0] + found[i]);
                cv::Vec3d X = c1 + ray * (f * base / disp);
                double difference = 0.0, error = nan;

                if (third)
                {
                    const double p3 = phaseAt(*third, X, set.maxInterpolationDifference);
                    if (!valid(p3))
                    {
                        continue;
                    }
                    double phase2 = p1[c], phase3 = p3;
                    if (set.projectorWeight > 0.0)
                    {
                        // one Gauss-Newton step from the solution of both cameras to the minimum of
                        // (p1 - p2)^2 / 2 + weight * (p1 + p2 - 2 * p3)^2 / 2
                        const int k = std::min((int)found[i], cols[1] - 2);
                        const double g2 = -(p2[k + 1] - p2[k]);
                        const double g3 = phaseAt(*third, c1 + ray * (f * base / (disp + 1.0)), set.maxInterpolationDifference) - p3;
                        const double j1 = -g2, j2 = g2 - 2.0 * g3, w = set.projectorWeight;
                        const double step = -w * j2 * 2.0 * (p1[c] - p3) / (j1 * j1 + w * j2 * j2);
                        if (valid(step) && std::abs(step) < 2.0)
                        {
                            disp += step;
                            phase2 += g2 * step;
                            phase3 += g3 * step;
                            X = c1 + ray * (f * base / disp);
                        }
                    }
                    difference = std::max(std::abs(p1[c] - phase2), std::max(std::abs(p1[c] - phase3), std::abs(phase2 - phase3)));
                    error = 0.5 * (p1[c] + phase2) - phase3;
                    if (!(difference < set.maxPhaseDifference))
                    {
                        continue;
                    }
                }
                else if (set.checkReverse)
                {
                    const double x2 = u[1][0] + found[i];
                    const double rFrom = std::max(0.0, std::floor(x2 + dispMin - u[0][0]));
                    const double rTo = std::min(cols[0] - 1.0, std::ceil(x2 + dispMax - u[0][0]));
                    findPhase(p1, index1, (int)rFrom, (int)rTo, p1[c], set.maxInterpolationDifference, reverse);
                    if (reverse.size() > 1)
                    {
                        continue;
                    }
                }

                if (X[2] >= zLimit[0] && X[2] <= zLimit[1] && difference < best)
                {
                    best = difference;
                    points.at<cv::Vec3d>(r, c) = X;
                    quality.at<cv::Vec2d>(r, c) = cv::Vec2d(difference, error);
                }
            }
        }
    }

    // surface -> grid. Neighboured pixels are only connected if the surface between them is not nearly parallel to the ray
    const double sign = (middle - c1)[2] >= 0.0 ? 1.0 : -1.0;
    const double maxSlope = 8.0;
    for (int r = 0; r + 1 < rows; ++r)
    {
        for (int c = 0; c + 1 < cols[0]; ++c)
        {
            const cv::Vec3d *X[4];
            const cv::Vec2d *Q[4];
            double range[4];
            for (int i = 0; i < 4; ++i)
            {
                X[i] = &points.at<cv::Vec3d>(r + (i >> 1), c + (i & 1));
                Q[i] = &quality.at<cv::Vec2d>(r + (i >> 1), c + (i & 1));
                range[i] = ez.dot(*X[i] - c1);
            }
            static const int corners[2][3] = { { 0, 1, 2 }, { 1, 3, 2 } };
            for (int k = 0; k < 2; ++k)
            {
                const int *n = corners[k];
                const double a = range[n[0]], b = range[n[1]], d = range[n[2]];
                const double lo = std::min(a, std::min(b, d)), hi = std::max(a, std::max(b, d));
                if (valid(a) && valid(b) && valid(d) && hi - lo <= maxSlope * lo / f)
                {
                    const cv::Vec3d *Xt[3] = { X[n[0]], X[n[1]], X[n[2]] };
                    const cv::Vec2d *Qt[3] = { Q[n[0]], Q[n[1]], Q[n[2]] };
                    drawTriangle(vol, Xt, Qt, sign, grid);
                }
            }
        }
    }
    return NULL;
}

} // namespace rectifiedSearch

#endif // RECTIFIEDSEARCH_H
