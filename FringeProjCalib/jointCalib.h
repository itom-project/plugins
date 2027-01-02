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

#ifndef JOINTCALIB_H
#define JOINTCALIB_H

/*
Least squares calibration of one or several rigidly mounted devices (cameras, projectors)
from views of a planar target. Only depends on OpenCV.

Unknown parameters:
    - per device:           fx, fy, cx, cy, k1, k2, p1, p2, k3 (OpenCV distortion model)
    - per device except 0:  ONE rotation and translation, device 0 -> device d, common to all views
    - per view:             ONE rotation and translation, target -> device 0, common to all devices
    - optional, 1 device:   smooth free-form correction of the lens model, see FreeForm
    - optional:             position of every target point, held close to its nominal position by a tolerance
    - optional:             bow of the target, z = b0*x^2 + b1*x*y + b2*y^2 (x, y scaled to -1..1)
*/

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>

namespace jointCalib
{

enum Flags
{
    flagRefine = 1,      //!< non linear optimisation of the reprojection error (needs the grid points)
    flagDistortion = 2,  //!< estimate k1, k2, p1, p2
    flagK3 = 4,          //!< additionally estimate k3
    flagTargetBow = 8,   //!< estimate a second order bow of the calibration target
    flagFreeForm = 16,   //!< additionally estimate a free-form correction of one device (projector)
    flagTargetPoints = 32 //!< additionally estimate the true positions of the target points
};

enum { NK = 9 };

//-----------------------------------------------------------------------------------------------
/*!
Free-form correction for deviations that the lens model cannot describe. The ideal pixel (u, v), calculated
with the camera matrix, is moved by (du, dv) before the lens distortion is applied:

    x = (u - u0) / su,  y = (v - v0) / sv,  du = sum(cu_i * x^a_i * y^b_i),  dv = sum(cv_i * x^a_i * y^b_i)

with all terms of order 3 and 4. Lower orders are left out, since they are nearly the same as a change of the pose
or the camera matrix. As the correction acts before the distortion, a map that was undistorted as
usual is corrected by reading it at (u + du, v + dv), see correctMap.
Outside of the calibrated region (|x|, |y| > 1) the value at the border is used.
*/
struct FreeForm
{
    enum { NT = 9, N = 4 + 2 * NT }; // u0, v0, su, sv, NT coefficients for u, NT for v

    //! terms at (x, y), optionally their derivatives with respect to x and y
    static void terms(double x, double y, double *b, double *bx = NULL, double *by = NULL)
    {
        const double px[5] = { 1.0, x, x * x, x * x * x, x * x * x * x };
        const double py[5] = { 1.0, y, y * y, y * y * y, y * y * y * y };
        int n = 0;
        for (int order = 3; order <= 4; ++order)
        {
            for (int i = 0; i <= order; ++i, ++n)
            {
                const int j = order - i;
                b[n] = px[i] * py[j];
                if (bx) bx[n] = i ? i * px[i - 1] * py[j] : 0.0;
                if (by) by[n] = j ? j * px[i] * py[j - 1] : 0.0;
            }
        }
    }

    static cv::Vec2d shift(const double *f, double u, double v)
    {
        double b[NT];
        terms(std::max(-1.0, std::min(1.0, (u - f[0]) / f[2])), std::max(-1.0, std::min(1.0, (v - f[1]) / f[3])), b);
        cv::Vec2d s(0.0, 0.0);
        for (int i = 0; i < NT; ++i)
        {
            s[0] += f[4 + i] * b[i];
            s[1] += f[4 + NT + i] * b[i];
        }
        return s;
    }

    //! map: CV_64F, undistorted with the lens model. coeffs: [1 x N] CV_64F
    static cv::Mat correctMap(const cv::Mat &map, const cv::Mat &coeffs)
    {
        const double *f = coeffs.ptr<double>(0);
        cv::Mat out(map.size(), CV_64F, cv::Scalar(std::numeric_limits<double>::quiet_NaN()));
        for (int m = 0; m < map.rows; ++m)
        {
            double *o = out.ptr<double>(m);
            for (int n = 0; n < map.cols; ++n)
            {
                const cv::Vec2d s = shift(f, n, m);
                const double u = n + s[0], v = m + s[1];
                if (!(u >= 0.0 && v >= 0.0 && u <= map.cols - 1 && v <= map.rows - 1)) continue;
                const int i = std::min((int)u, map.cols - 2), j = std::min((int)v, map.rows - 2);
                const double a = u - i, b = v - j;
                const double *p = map.ptr<double>(j), *q = map.ptr<double>(j + 1);
                o[n] = (1.0 - b) * ((1.0 - a) * p[i] + a * p[i + 1]) + b * ((1.0 - a) * q[i] + a * q[i + 1]);
            }
        }
        return out;
    }
};

struct Problem
{
    Problem() : freeFormDevice(-1), targetTolerance(0.0) {}

    // obs[d][v]: [nPts x 2] CV_64F image points. Points that are not visible are NaN.
    std::vector<std::vector<cv::Mat> > obs;
    cv::Mat board; // [nPts x 2] CV_64F target points in the plane z = 0
    int freeFormDevice; // device with the free-form correction if flagFreeForm is set, -1: last device
    double targetTolerance; // expected error (standard deviation) of the target points if flagTargetPoints is set, 0: defaultTolerance
};

struct Result
{
    std::vector<cv::Mat> intr;    // per device [1 x 9]: fx, fy, cx, cy, k1, k2, p1, p2, k3
    std::vector<cv::Mat> intrStd; // standard deviations of intr
    std::vector<cv::Mat> rel;     // per device [1 x 6]: rotation vector, translation from device 0 to d
    std::vector<cv::Mat> pose;    // per view [1 x 6]: rotation vector, translation from target to device 0
    double bow[3];
    cv::Mat target;               // [nPts x 3] estimated target points, empty without flagTargetPoints
    cv::Mat freeForm;             // [1 x FreeForm::N], empty without flagFreeForm
    std::vector<double> rms;      // per device, root mean square distance in pixels
    double rmsAll;
};

//-----------------------------------------------------------------------------------------------
//! 1/200 of the distance between neighboured points, e.g. 0.1 mm for 20 mm
inline double defaultTolerance(const cv::Mat &board)
{
    std::vector<double> next;
    for (int i = 0; i < board.rows; ++i)
    {
        double d = std::numeric_limits<double>::max();
        for (int j = 0; j < board.rows; ++j)
        {
            if (j != i) d = std::min(d, cv::norm(board.row(i) - board.row(j)));
        }
        next.push_back(d);
    }
    std::sort(next.begin(), next.end());
    return next[next.size() / 2] / 200.0;
}

//-----------------------------------------------------------------------------------------------
inline cv::Mat cameraMatrix(const cv::Mat &intr)
{
    const double *k = intr.ptr<double>(0);
    return cv::Mat(cv::Matx33d(k[0], 0.0, k[2], 0.0, k[1], k[3], 0.0, 0.0, 1.0));
}

//-----------------------------------------------------------------------------------------------
//! closed form solution (Z. Zhang) for the camera matrix, H are the homographies target -> image
inline bool intrinsicsFromHomographies(const std::vector<cv::Mat> &H, bool skew, cv::Mat &A)
{
    const int n = (int)H.size();
    if (n < 3)
    {
        return false;
    }

    // normalise the image coordinates, otherwise the equations are badly conditioned
    double cx = 0.0, cy = 0.0;
    for (int i = 0; i < n; ++i)
    {
        cx += H[i].at<double>(0, 2) / H[i].at<double>(2, 2) / n;
        cy += H[i].at<double>(1, 2) / H[i].at<double>(2, 2) / n;
    }
    const double s = std::abs(cx) + std::abs(cy) + 1.0;
    const cv::Mat N = cv::Mat(cv::Matx33d(1.0 / s, 0.0, -cx / s, 0.0, 1.0 / s, -cy / s, 0.0, 0.0, 1.0));

    cv::Mat V = cv::Mat::zeros(2 * n + (skew ? 0 : 1), 6, CV_64F);
    for (int i = 0; i < n; ++i)
    {
        cv::Mat h = N * H[i];
        h = h / cv::norm(h.col(0));
        for (int r = 0; r < 2; ++r)
        {
            // r = 0: h1' B h2 = 0,   r = 1: h1' B h1 - h2' B h2 = 0
            for (int q = 0; q < (r == 0 ? 1 : 2); ++q)
            {
                const cv::Mat a = h.col(r == 0 ? 0 : q);
                const cv::Mat b = h.col(r == 0 ? 1 : q);
                const double f = q == 0 ? 1.0 : -1.0;
                const double a0 = a.at<double>(0), a1 = a.at<double>(1), a2 = a.at<double>(2);
                const double b0 = b.at<double>(0), b1 = b.at<double>(1), b2 = b.at<double>(2);
                double *v = V.ptr<double>(2 * i + r);
                v[0] += f * a0 * b0;
                v[1] += f * (a0 * b1 + a1 * b0);
                v[2] += f * a1 * b1;
                v[3] += f * (a2 * b0 + a0 * b2);
                v[4] += f * (a2 * b1 + a1 * b2);
                v[5] += f * a2 * b2;
            }
        }
    }
    if (!skew)
    {
        V.at<double>(2 * n, 1) = 1.0e3 * n; // B12 = 0
    }

    cv::SVD svd(V, cv::SVD::FULL_UV);
    const double *b = svd.vt.ptr<double>(5); // the solution is the last ROW of vt
    const double B11 = b[0], B12 = skew ? b[1] : 0.0, B22 = b[2], B13 = b[3], B23 = b[4], B33 = b[5];
    const double den = B11 * B22 - B12 * B12;
    if (B11 == 0.0 || den <= 0.0)
    {
        return false;
    }
    const double v0 = (B12 * B13 - B11 * B23) / den;
    const double lambda = B33 - (B13 * B13 + v0 * (B12 * B13 - B11 * B23)) / B11;
    if (lambda / B11 <= 0.0 || lambda * B11 / den <= 0.0)
    {
        return false;
    }
    const double alpha = std::sqrt(lambda / B11);
    const double beta = std::sqrt(lambda * B11 / den);
    const double gamma = -B12 * alpha * alpha * beta / lambda;
    const double u0 = gamma * v0 / beta - B13 * alpha * alpha / lambda;

    A = N.inv() * cv::Mat(cv::Matx33d(alpha, gamma, u0, 0.0, beta, v0, 0.0, 0.0, 1.0));
    return true;
}

//-----------------------------------------------------------------------------------------------
//! pose of the target (rotation vector, translation) from a homography target -> image
inline cv::Mat poseFromHomography(const cv::Mat &H, const cv::Mat &A)
{
    cv::Mat M = A.inv() * H;
    double scale = 2.0 / (cv::norm(M.col(0)) + cv::norm(M.col(1)));
    if (M.at<double>(2, 2) < 0.0)
    {
        scale = -scale; // the target has to be in front of the device
    }
    M = M * scale;

    cv::Mat R(3, 3, CV_64F);
    cv::Mat c0 = R.col(0), c1 = R.col(1), c2 = R.col(2);
    M.col(0).copyTo(c0);
    M.col(1).copyTo(c1);
    cv::Mat r3 = M.col(0).cross(M.col(1));
    r3.copyTo(c2);
    cv::SVD svd(R); // closest pure rotation
    R = svd.u * svd.vt;

    cv::Mat rvec;
    cv::Rodrigues(R, rvec);
    cv::Mat pose(1, 6, CV_64F);
    for (int i = 0; i < 3; ++i)
    {
        pose.at<double>(0, i) = rvec.at<double>(i);
        pose.at<double>(0, i + 3) = M.at<double>(i, 2);
    }
    return pose;
}

//-----------------------------------------------------------------------------------------------
//! Levenberg-Marquardt solver, see description on top of this file
class Solver
{
public:
    Solver(const Problem &p) :
        m_p(p), m_nd((int)p.obs.size()), m_nv((int)p.obs[0].size()), m_np(p.board.rows)
    {
        m_relStart = NK * m_nd;
        m_poseStart = m_relStart + 6 * (m_nd - 1);
        m_bowStart = m_poseStart + 6 * m_nv;
        m_ffStart = m_bowStart + 3;
        m_n = m_ffStart + 2 * FreeForm::NT;
        m_ffDevice = -1;
        m_usePrior = true;
        m_pointPrior = 0.0;
        m_x = cv::Mat::zeros(m_n, 1, CV_64F);
        m_weight.assign(m_nd, 1.0);

        double maxVal = 0.0;
        for (int i = 0; i < m_np; ++i)
        {
            maxVal = std::max(maxVal, std::max(std::abs(p.board.at<double>(i, 0)), std::abs(p.board.at<double>(i, 1))));
        }
        m_basis = cv::Mat(m_np, 3, CV_64F);
        for (int i = 0; i < m_np; ++i)
        {
            const double x = p.board.at<double>(i, 0) / maxVal, y = p.board.at<double>(i, 1) / maxVal;
            m_basis.at<double>(i, 0) = x * x;
            m_basis.at<double>(i, 1) = x * y;
            m_basis.at<double>(i, 2) = y * y;
        }
    }

    double *intr(int d) { return m_x.ptr<double>(0) + NK * d; }
    double *rel(int d) { return m_x.ptr<double>(0) + m_relStart + 6 * (d - 1); }
    double *pose(int v) { return m_x.ptr<double>(0) + m_poseStart + 6 * v; }
    double *bow() { return m_x.ptr<double>(0) + m_bowStart; }

    //! use the free-form correction for device d
    void setFreeForm(int d)
    {
        double lo[2], hi[2];
        for (int c = 0; c < 2; ++c)
        {
            lo[c] = std::numeric_limits<double>::max();
            hi[c] = -lo[c];
            for (int v = 0; v < m_nv; ++v)
            {
                for (int i = 0; i < m_np; ++i)
                {
                    const double o = m_p.obs[d][v].at<double>(i, c);
                    if (o == o)
                    {
                        lo[c] = std::min(lo[c], o);
                        hi[c] = std::max(hi[c], o);
                    }
                }
            }
            m_ffScale[c] = 0.5 * (lo[c] + hi[c]);
            m_ffScale[c + 2] = std::max(1.0, 0.5 * (hi[c] - lo[c]) * 1.05); // ideal and observed pixels differ
        }
        m_ffDevice = d;
    }

    //! estimate the target points. sigma: expected error, keeps the scale and the position of the target
    void setTargetPoints(double sigma)
    {
        // The noise levels of the devices are distances, i.e. 2 * variance of one coordinate. The same is used here.
        m_pointPrior = 0.5 / (sigma * sigma);
        m_t = cv::Mat::zeros(3 * m_np, 1, CV_64F);
    }

    //! nDist: number of free distortion parameters (0, 1: k1, 4: k1 k2 p1 p2, 5: also k3)
    bool optimise(int nDist, bool bow, int maxIter = 200)
    {
        std::vector<int> freeIdx;
        for (int i = 0; i < m_n; ++i)
        {
            if (i < m_relStart && (i % NK) >= 4 + nDist) continue;
            if (i >= m_bowStart && i < m_ffStart && !bow) continue;
            if (i >= m_ffStart && m_ffDevice < 0) continue;
            freeIdx.push_back(i);
        }
        const int nf = (int)freeIdx.size();

        cv::Mat A, g;
        double cost = evaluate(m_x, m_t, &A, &g);
        double lambda = 1.0e-3;
        int small = 0;
        for (int it = 0; it < maxIter && small < 3; ++it)
        {
            cv::Mat Af(nf, nf, CV_64F), gf(nf, 1, CV_64F), step;
            for (int i = 0; i < nf; ++i)
            {
                gf.at<double>(i) = -g.at<double>(freeIdx[i]);
                for (int j = 0; j < nf; ++j) Af.at<double>(i, j) = A.at<double>(freeIdx[i], freeIdx[j]);
            }

            bool accepted = false;
            for (int tries = 0; tries < 12 && !accepted; ++tries)
            {
                // scaled to a unit diagonal, since the parameters have very different magnitudes
                cv::Mat S(nf, nf, CV_64F), gs(nf, 1, CV_64F);
                for (int i = 0; i < nf; ++i)
                {
                    const double di = std::sqrt(std::max(Af.at<double>(i, i), 1.0e-300));
                    gs.at<double>(i) = gf.at<double>(i) / di;
                    for (int j = 0; j < nf; ++j)
                    {
                        S.at<double>(i, j) = Af.at<double>(i, j) / di / std::sqrt(std::max(Af.at<double>(j, j), 1.0e-300));
                    }
                    S.at<double>(i, i) += lambda;
                }
                cv::Mat WV;
                if (m_pointPrior > 0.0)
                {
                    eliminatePoints(freeIdx, Af, lambda, S, &gs, WV);
                }
                if (!cv::solve(S, gs, step, cv::DECOMP_CHOLESKY))
                {
                    lambda = std::max(lambda * 10.0, 1.0e-10);
                    continue;
                }

                cv::Mat xNew = m_x.clone();
                for (int i = 0; i < nf; ++i)
                {
                    xNew.at<double>(freeIdx[i]) += step.at<double>(i) / std::sqrt(std::max(Af.at<double>(i, i), 1.0e-300));
                }
                cv::Mat tNew = m_t.clone(); // no reference, m_t has to stay unchanged if the step is rejected
                if (m_pointPrior > 0.0)
                {
                    // the points follow from the step of all other parameters
                    cv::Mat dx(nf, 1, CV_64F);
                    for (int i = 0; i < nf; ++i) dx.at<double>(i) = xNew.at<double>(freeIdx[i]) - m_x.at<double>(freeIdx[i]);
                    tNew = m_t - WV.t() * dx;
                    for (int i = 0; i < m_np; ++i)
                    {
                        const cv::Vec3d d = damped(i, lambda).inv() * m_pointG[i];
                        for (int a = 0; a < 3; ++a) tNew.at<double>(3 * i + a) -= d[a];
                    }
                }
                const double costNew = evaluate(xNew, tNew, NULL, NULL);
                if (costNew <= cost) // false for NaN
                {
                    small = (cost - costNew) <= 1.0e-10 * cost ? small + 1 : 0;
                    m_x = xNew;
                    m_t = tNew;
                    accepted = true;
                    lambda = std::max(lambda * 0.1, 1.0e-14);
                }
                else
                {
                    lambda *= 10.0;
                }
            }
            if (!accepted)
            {
                break; // no further improvement possible
            }
            cost = evaluate(m_x, m_t, &A, &g);
        }

        // standard deviations
        cv::Mat Af(nf, nf, CV_64F), C;
        for (int i = 0; i < nf; ++i)
        {
            for (int j = 0; j < nf; ++j) Af.at<double>(i, j) = A.at<double>(freeIdx[i], freeIdx[j]);
        }
        cv::Mat scale(nf, 1, CV_64F);
        for (int i = 0; i < nf; ++i) scale.at<double>(i) = 1.0 / std::sqrt(std::max(Af.at<double>(i, i), 1.0e-300));
        cv::Mat reduced = Af.mul(scale * scale.t());
        if (m_pointPrior > 0.0)
        {
            cv::Mat WV;
            eliminatePoints(freeIdx, Af, 0.0, reduced, NULL, WV);
        }
        Af = reduced;
        cv::invert(Af, C, cv::DECOMP_SVD);
        const double s2 = cost / std::max(1, m_nObs - nf);
        m_std = cv::Mat::zeros(m_n, 1, CV_64F);
        for (int i = 0; i < nf; ++i)
        {
            m_std.at<double>(freeIdx[i]) = std::sqrt(std::max(0.0, C.at<double>(i, i) * s2)) * scale.at<double>(i);
        }
        return cost == cost && cost < std::numeric_limits<double>::max();
    }

    //! noise level of a device in pixels, more precise devices get a higher weight
    void setNoise(int d, double sigma) { m_weight[d] = 1.0 / std::max(sigma, 1.0e-9); }

    Result result()
    {
        Result r;
        const std::vector<double> w = m_weight;
        m_weight.assign(m_nd, 1.0);
        m_usePrior = false;
        const double cost = evaluate(m_x, m_t, NULL, NULL);
        m_weight = w;
        m_usePrior = true;
        r.rms = m_rms;
        r.rmsAll = std::sqrt(2.0 * cost / m_nObs);
        for (int d = 0; d < m_nd; ++d)
        {
            r.intr.push_back(cv::Mat(1, NK, CV_64F, intr(d)).clone());
            r.intrStd.push_back(cv::Mat(1, NK, CV_64F, m_std.ptr<double>(0) + NK * d).clone());
            r.rel.push_back(d == 0 ? cv::Mat(cv::Mat::zeros(1, 6, CV_64F)) : cv::Mat(1, 6, CV_64F, rel(d)).clone());
        }
        for (int v = 0; v < m_nv; ++v) r.pose.push_back(cv::Mat(1, 6, CV_64F, pose(v)).clone());
        for (int i = 0; i < 3; ++i) r.bow[i] = bow()[i];
        if (m_pointPrior > 0.0)
        {
            r.target = cv::Mat(m_np, 3, CV_64F);
            for (int i = 0; i < m_np; ++i)
            {
                const cv::Vec3d p = targetPoint(i, m_x.ptr<double>(0) + m_bowStart, m_t);
                for (int a = 0; a < 3; ++a) r.target.at<double>(i, a) = p[a];
            }
        }
        if (m_ffDevice >= 0)
        {
            r.freeForm = cv::Mat(1, FreeForm::N, CV_64F);
            for (int i = 0; i < FreeForm::N; ++i) r.freeForm.at<double>(0, i) = i < 4 ? m_ffScale[i] : m_x.at<double>(m_ffStart + i - 4);
        }
        return r;
    }

private:
    cv::Vec3d targetPoint(int i, const double *q, const cv::Mat &t) const
    {
        const double *b = m_basis.ptr<double>(i);
        cv::Vec3d p(m_p.board.at<double>(i, 0), m_p.board.at<double>(i, 1), b[0] * q[0] + b[1] * q[1] + b[2] * q[2]);
        if (m_pointPrior > 0.0)
        {
            for (int a = 0; a < 3; ++a) p[a] += t.at<double>(3 * i + a);
        }
        return p;
    }

    cv::Matx33d damped(int i, double lambda) const
    {
        cv::Matx33d V = m_pointA[i];
        for (int a = 0; a < 3; ++a) V(a, a) *= 1.0 + lambda;
        return V;
    }

    /*!
    Removes the target points from the normal equations. Every point is only coupled to the other parameters and
    not to other points, therefore only 3 x 3 matrices have to be inverted (Schur complement).
    S, gs: normal equations of the other parameters, scaled by the diagonal of Af. WV: coupling * inverse, for the step of the points
    */
    void eliminatePoints(const std::vector<int> &freeIdx, const cv::Mat &Af, double lambda, cv::Mat &S, cv::Mat *gs, cv::Mat &WV) const
    {
        const int nf = (int)freeIdx.size();
        cv::Mat W(nf, 3 * m_np, CV_64F), G(3 * m_np, 1, CV_64F);
        WV = cv::Mat(nf, 3 * m_np, CV_64F);
        for (int i = 0; i < nf; ++i)
        {
            cv::Mat row = W.row(i);
            m_pointW.row(freeIdx[i]).copyTo(row);
        }
        for (int p = 0; p < m_np; ++p)
        {
            const cv::Matx33d V = damped(p, lambda).inv();
            for (int a = 0; a < 3; ++a) G.at<double>(3 * p + a) = m_pointG[p][a];
            for (int i = 0; i < nf; ++i)
            {
                const double *w = W.ptr<double>(i) + 3 * p;
                double *o = WV.ptr<double>(i) + 3 * p;
                for (int a = 0; a < 3; ++a) o[a] = w[0] * V(0, a) + w[1] * V(1, a) + w[2] * V(2, a);
            }
        }
        const cv::Mat C = WV * W.t(), c = WV * G;
        for (int i = 0; i < nf; ++i)
        {
            const double di = std::sqrt(std::max(Af.at<double>(i, i), 1.0e-300));
            if (gs) gs->at<double>(i) += c.at<double>(i) / di;
            for (int j = 0; j < nf; ++j) S.at<double>(i, j) -= C.at<double>(i, j) / di / std::sqrt(std::max(Af.at<double>(j, j), 1.0e-300));
        }
    }

    //! like cv::projectPoints, but with the free-form correction. F: derivatives of the coefficients
    void projectFreeForm(const cv::Mat &obj, const cv::Mat &r, const cv::Mat &t, const cv::Mat &K, const cv::Mat &dist,
        const double *coeffs, cv::Mat &img, cv::Mat *J, cv::Mat *F) const
    {
        const int NT = FreeForm::NT;
        const double fx = K.at<double>(0, 0), fy = K.at<double>(1, 1), cx = K.at<double>(0, 2), cy = K.at<double>(1, 2);
        cv::Mat Rm, dR;
        cv::Rodrigues(r, Rm, dR); // dR: [3 x 9], derivatives of the elements of R
        const cv::Matx33d R(Rm);
        const cv::Vec3d T(t.at<double>(0), t.at<double>(1), t.at<double>(2));

        cv::Mat moved(m_np, 1, CV_64FC3);
        std::vector<cv::Vec3d> P(m_np);
        std::vector<cv::Vec2d> S(m_np);
        std::vector<cv::Matx22d> G(m_np);
        std::vector<double> b(NT * m_np);
        for (int i = 0; i < m_np; ++i)
        {
            const cv::Vec3d q = R * obj.at<cv::Vec3d>(i) + T;
            double bx[FreeForm::NT], by[FreeForm::NT], *bi = &b[NT * i];
            FreeForm::terms((fx * q[0] / q[2] + cx - m_ffScale[0]) / m_ffScale[2], (fy * q[1] / q[2] + cy - m_ffScale[1]) / m_ffScale[3], bi, bx, by);
            cv::Vec2d s(0.0, 0.0);
            cv::Matx22d g = cv::Matx22d::zeros(); // derivatives of the shift, du/du du/dv, dv/du dv/dv
            for (int n = 0; n < NT; ++n)
            {
                for (int c = 0; c < 2; ++c)
                {
                    const double a = coeffs[c * NT + n];
                    s[c] += a * bi[n];
                    g(c, 0) += a * bx[n] / m_ffScale[2];
                    g(c, 1) += a * by[n] / m_ffScale[3];
                }
            }
            P[i] = q;
            S[i] = s;
            G[i] = g;
            moved.at<cv::Vec3d>(i) = cv::Vec3d(q[0] + q[2] * s[0] / fx, q[1] + q[2] * s[1] / fy, q[2]);
        }

        const cv::Mat zero = cv::Mat::zeros(3, 1, CV_64F);
        if (!J)
        {
            cv::projectPoints(moved, zero, zero, K, dist, img);
            return;
        }
        cv::projectPoints(moved, zero, zero, K, dist, img, *J);

        *F = cv::Mat::zeros(2 * m_np, 2 * NT, CV_64F);
        for (int i = 0; i < m_np; ++i)
        {
            const cv::Vec3d &q = P[i], x = obj.at<cv::Vec3d>(i);
            const double nx = q[0] / q[2], ny = q[1] / q[2];
            // D: derivative of the image point with respect to the corrected ideal pixel
            cv::Matx22d D;
            for (int c = 0; c < 2; ++c)
            {
                D(c, 0) = J->at<double>(2 * i + c, 3) * q[2] / fx;
                D(c, 1) = J->at<double>(2 * i + c, 4) * q[2] / fy;
            }
            const cv::Matx22d DG = D * G[i];
            const cv::Matx23d point = (D + DG) * cv::Matx23d(fx / q[2], 0.0, -fx * nx / q[2], 0.0, fy / q[2], -fy * ny / q[2]);
            cv::Matx33d rot; // derivative of the point in device coordinates with respect to r
            for (int k = 0; k < 3; ++k)
            {
                const double *e = dR.ptr<double>(k);
                for (int n = 0; n < 3; ++n) rot(n, k) = e[3 * n] * x[0] + e[3 * n + 1] * x[1] + e[3 * n + 2] * x[2];
            }
            const cv::Matx23d pr = point * rot;
            for (int c = 0; c < 2; ++c)
            {
                double *j = J->ptr<double>(2 * i + c), *f = F->ptr<double>(2 * i + c);
                for (int k = 0; k < 3; ++k)
                {
                    j[k] = pr(c, k);
                    j[3 + k] = point(c, k);
                }
                j[6] += DG(c, 0) * nx - D(c, 0) * S[i][0] / fx;
                j[7] += DG(c, 1) * ny - D(c, 1) * S[i][1] / fy;
                j[8] += DG(c, 0);
                j[9] += DG(c, 1);
                for (int n = 0; n < NT; ++n)
                {
                    f[n] = D(c, 0) * b[NT * i + n];
                    f[NT + n] = D(c, 1) * b[NT * i + n];
                }
            }
        }
    }

    //! weighted sum of squares, optionally the normal equations A = J'J, g = J'r. t: corrections of the target points
    double evaluate(const cv::Mat &x, const cv::Mat &t, cv::Mat *A, cv::Mat *g)
    {
        const double *px = x.ptr<double>(0);
        if (A)
        {
            *A = cv::Mat::zeros(m_n, m_n, CV_64F);
            *g = cv::Mat::zeros(m_n, 1, CV_64F);
            if (m_pointPrior > 0.0)
            {
                m_pointW = cv::Mat::zeros(m_n, 3 * m_np, CV_64F);
                m_pointA.assign(m_np, cv::Matx33d::zeros());
                m_pointG.assign(m_np, cv::Vec3d(0.0, 0.0, 0.0));
            }
        }
        std::vector<double> sum(m_nd, 0.0);
        std::vector<int> num(m_nd, 0);

        cv::Mat obj(m_np, 1, CV_64FC3);
        for (int i = 0; i < m_np; ++i)
        {
            obj.at<cv::Vec3d>(i) = targetPoint(i, px + m_bowStart, t);
        }

        for (int d = 0; d < m_nd; ++d)
        {
            const cv::Mat k(1, NK, CV_64F, const_cast<double *>(px + NK * d));
            const cv::Mat K = cameraMatrix(k), dist = k.colRange(4, NK);
            for (int v = 0; v < m_nv; ++v)
            {
                const cv::Mat r1(3, 1, CV_64F, const_cast<double *>(px + m_poseStart + 6 * v));
                const cv::Mat t1(3, 1, CV_64F, const_cast<double *>(px + m_poseStart + 6 * v + 3));
                cv::Mat r = r1, t = t1, c[8];
                if (d > 0)
                {
                    const cv::Mat r2(3, 1, CV_64F, const_cast<double *>(px + m_relStart + 6 * (d - 1)));
                    const cv::Mat t2(3, 1, CV_64F, const_cast<double *>(px + m_relStart + 6 * (d - 1) + 3));
                    cv::Mat r3, t3;
                    // c: dr/dr1, dr/dt1, dr/dr2, dr/dt2, dt/dr1, dt/dt1, dt/dr2, dt/dt2
                    cv::composeRT(r1, t1, r2, t2, r3, t3, c[0], c[1], c[2], c[3], c[4], c[5], c[6], c[7]);
                    r = r3;
                    t = t3;
                }

                cv::Mat img, J, F;
                if (d == m_ffDevice)
                {
                    projectFreeForm(obj, r, t, K, dist, px + m_ffStart, img, A ? &J : NULL, &F);
                }
                else if (A)
                {
                    cv::projectPoints(obj, r, t, K, dist, img, J);
                }
                else
                {
                    cv::projectPoints(obj, r, t, K, dist, img);
                }
                const double w = m_weight[d];

                cv::Mat Jp; // derivatives with respect to the target points
                cv::Mat L; // columns: intrinsics 9, relative pose 6, target pose 6, bow 3, free form
                int idx[NK + 6 + 6 + 3 + 2 * FreeForm::NT];
                int nc = 0;
                if (A)
                {
                    nc = NK + 15 + (F.empty() ? 0 : F.cols);
                    L = cv::Mat::zeros(2 * m_np, nc, CV_64F);
                    const cv::Mat Jr = J.colRange(0, 3), Jt = J.colRange(3, 6);
                    cv::Mat part = L.colRange(0, NK);
                    J.colRange(6, 6 + NK).copyTo(part);
                    part = L.colRange(NK + 6, NK + 9);
                    cv::Mat(d ? cv::Mat(Jr * c[0] + Jt * c[4]) : Jr).copyTo(part);
                    part = L.colRange(NK + 9, NK + 12);
                    cv::Mat(d ? cv::Mat(Jr * c[1] + Jt * c[5]) : Jt).copyTo(part);
                    if (d)
                    {
                        part = L.colRange(NK, NK + 3);
                        cv::Mat(Jr * c[2] + Jt * c[6]).copyTo(part);
                        part = L.colRange(NK + 3, NK + 6);
                        cv::Mat(Jr * c[3] + Jt * c[7]).copyTo(part);
                    }
                    cv::Mat R;
                    cv::Rodrigues(r, R);
                    const cv::Mat Jz = Jt * R.col(2);
                    if (m_pointPrior > 0.0) Jp = Jt * R * w;
                    for (int i = 0; i < 2 * m_np; ++i)
                    {
                        for (int q = 0; q < 3; ++q) L.at<double>(i, NK + 12 + q) = Jz.at<double>(i) * m_basis.at<double>(i / 2, q);
                    }
                    if (!F.empty())
                    {
                        part = L.colRange(NK + 15, nc);
                        F.copyTo(part);
                    }
                    for (int i = NK + 15; i < nc; ++i) idx[i] = m_ffStart + i - NK - 15;
                    for (int i = 0; i < NK; ++i) idx[i] = NK * d + i;
                    for (int i = 0; i < 6; ++i) idx[NK + i] = d ? m_relStart + 6 * (d - 1) + i : 0; // columns are 0 for d = 0
                    for (int i = 0; i < 6; ++i) idx[NK + 6 + i] = m_poseStart + 6 * v + i;
                    for (int i = 0; i < 3; ++i) idx[NK + 12 + i] = m_bowStart + i;
                }

                cv::Mat res = cv::Mat::zeros(2 * m_np, 1, CV_64F);
                const cv::Mat &o = m_p.obs[d][v];
                for (int i = 0; i < m_np; ++i)
                {
                    const cv::Vec2d p = img.at<cv::Vec2d>(i);
                    const double ex = p[0] - o.at<double>(i, 0), ey = p[1] - o.at<double>(i, 1);
                    if (o.at<double>(i, 0) != o.at<double>(i, 0) || o.at<double>(i, 1) != o.at<double>(i, 1))
                    {
                        if (A)
                        {
                            cv::Mat rows = L.rowRange(2 * i, 2 * i + 2);
                            rows.setTo(0.0);
                        }
                        continue;
                    }
                    sum[d] += ex * ex + ey * ey;
                    num[d]++;
                    res.at<double>(2 * i) = ex * w;
                    res.at<double>(2 * i + 1) = ey * w;
                }

                if (A)
                {
                    L = L * w;
                    const cv::Mat LL = L.t() * L, Lr = L.t() * res;
                    for (int i = 0; i < nc; ++i)
                    {
                        g->at<double>(idx[i]) += Lr.at<double>(i);
                        for (int j = 0; j < nc; ++j) A->at<double>(idx[i], idx[j]) += LL.at<double>(i, j);
                    }
                    for (int i = 0; i < 2 * m_np && !Jp.empty(); ++i)
                    {
                        const int p = i / 2;
                        if (o.at<double>(p, 0) != o.at<double>(p, 0) || o.at<double>(p, 1) != o.at<double>(p, 1)) continue;
                        const double *j = Jp.ptr<double>(i), *l = L.ptr<double>(i);
                        for (int a = 0; a < 3; ++a)
                        {
                            m_pointG[p][a] += j[a] * res.at<double>(i);
                            for (int b = 0; b < 3; ++b) m_pointA[p](a, b) += j[a] * j[b];
                            for (int k = 0; k < nc; ++k) m_pointW.at<double>(idx[k], 3 * p + a) += l[k] * j[a];
                        }
                    }
                }
            }
        }

        double cost = 0.0;
        m_nObs = 0;
        m_rms.assign(m_nd, 0.0);
        for (int d = 0; d < m_nd; ++d)
        {
            cost += sum[d] * m_weight[d] * m_weight[d];
            m_nObs += 2 * num[d];
            m_rms[d] = std::sqrt(sum[d] / std::max(1, num[d]));
        }
        if (m_ffDevice >= 0 && m_usePrior)
        {
            // weak expectation that the coefficients are small (standard deviation 0.33 px), keeps terms
            // that the views hardly determine from growing
            const double w2 = 9.0;
            for (int i = m_ffStart; i < m_n; ++i)
            {
                cost += w2 * px[i] * px[i];
                if (A)
                {
                    A->at<double>(i, i) += w2;
                    g->at<double>(i) += w2 * px[i];
                }
            }
        }
        if (m_pointPrior > 0.0 && m_usePrior)
        {
            for (int i = 0; i < m_np; ++i)
            {
                for (int a = 0; a < 3; ++a)
                {
                    const double e = t.at<double>(3 * i + a);
                    cost += m_pointPrior * e * e;
                    if (A)
                    {
                        m_pointA[i](a, a) += m_pointPrior;
                        m_pointG[i][a] += m_pointPrior * e;
                    }
                }
            }
        }
        return cost;
    }

    const Problem &m_p;
    int m_nd, m_nv, m_np, m_n, m_relStart, m_poseStart, m_bowStart, m_ffStart, m_ffDevice, m_nObs;
    double m_ffScale[4];
    bool m_usePrior;
    cv::Mat m_x, m_std, m_basis;
    double m_pointPrior;                // weight of the nominal target points, 0: points are fixed
    cv::Mat m_t;                        // [3 * nPts x 1] corrections of the target points
    cv::Mat m_pointW;                   // normal equations, coupling of all other parameters and the points
    std::vector<cv::Matx33d> m_pointA;  // normal equations, one block per point
    std::vector<cv::Vec3d> m_pointG;
    std::vector<double> m_weight, m_rms;
};

//-----------------------------------------------------------------------------------------------
//! homography target -> image from the visible points of one view
inline cv::Mat viewHomography(const cv::Mat &board, const cv::Mat &img)
{
    std::vector<cv::Point2d> a, b;
    for (int i = 0; i < board.rows; ++i)
    {
        const double u = img.at<double>(i, 0), v = img.at<double>(i, 1);
        if (u == u && v == v)
        {
            a.push_back(cv::Point2d(board.at<double>(i, 0), board.at<double>(i, 1)));
            b.push_back(cv::Point2d(u, v));
        }
    }
    if (a.size() < 6)
    {
        return cv::Mat();
    }
    return cv::findHomography(cv::Mat(a), cv::Mat(b), 0);
}

//-----------------------------------------------------------------------------------------------
//! number of distortion parameters requested by flags
inline int numDist(int flags)
{
    return (flags & flagK3) ? 5 : ((flags & flagDistortion) ? 4 : 0);
}

//-----------------------------------------------------------------------------------------------
//! calibrate all devices of the problem together. Returns NULL if ok, else an error message
inline const char *calibrate(const Problem &p, int flags, Result &res)
{
    const int nd = (int)p.obs.size(), nv = (int)p.obs[0].size();
    std::vector<Result> single(nd);
    const double tolerance = p.targetTolerance > 0.0 ? p.targetTolerance : ((flags & flagTargetPoints) ? defaultTolerance(p.board) : 0.0);

    for (int d = 0; d < nd; ++d)
    {
        Problem q;
        q.board = p.board;
        q.obs.push_back(p.obs[d]);
        std::vector<cv::Mat> H;
        for (int v = 0; v < nv; ++v)
        {
            H.push_back(viewHomography(p.board, p.obs[d][v]));
            if (H.back().empty())
            {
                return "every view needs at least 6 visible points for every device";
            }
        }
        cv::Mat A;
        if (!intrinsicsFromHomographies(H, false, A))
        {
            return "no start values found, more views with clearly different tilt are needed";
        }

        // The start is refined step by step. This also works if the principal point is far from the
        // image centre (lens shift of a projector), where all parameters at once may end in a wrong minimum.
        Solver s(q);
        s.intr(0)[0] = A.at<double>(0, 0);
        s.intr(0)[1] = A.at<double>(1, 1);
        s.intr(0)[2] = A.at<double>(0, 2);
        s.intr(0)[3] = A.at<double>(1, 2);
        for (int v = 0; v < nv; ++v)
        {
            const cv::Mat pose = poseFromHomography(H[v], A);
            for (int i = 0; i < 6; ++i) s.pose(v)[i] = pose.at<double>(0, i);
        }
        const int n = numDist(flags);
        bool ok = s.optimise(0, false);
        if (n > 0) ok = ok && s.optimise(1, false) && s.optimise(4, false);
        if (n > 4) ok = ok && s.optimise(n, false);
        if (nd == 1 && (flags & flagTargetBow)) ok = ok && s.optimise(n, true);
        if (nd == 1 && (flags & flagTargetPoints) && ok)
        {
            s.setNoise(0, s.result().rms[0]);
            s.setTargetPoints(tolerance);
            ok = s.optimise(n, (flags & flagTargetBow) != 0);
        }
        if (!ok)
        {
            return "the optimisation did not converge";
        }
        single[d] = s.result();
    }

    if (nd == 1 && (flags & flagFreeForm))
    {
        return "the free-form correction needs at least two devices";
    }
    if (nd == 1)
    {
        res = single[0];
        return NULL;
    }

    Solver s(p);
    for (int d = 0; d < nd; ++d)
    {
        for (int i = 0; i < NK; ++i) s.intr(d)[i] = single[d].intr[0].at<double>(0, i);
    }
    for (int v = 0; v < nv; ++v)
    {
        for (int i = 0; i < 6; ++i) s.pose(v)[i] = single[0].pose[v].at<double>(0, i);
    }
    for (int d = 1; d < nd; ++d)
    {
        // start value of the relative pose: view whose translation is the median
        std::vector<std::pair<double, int> > order;
        std::vector<cv::Mat> all;
        for (int v = 0; v < nv; ++v)
        {
            cv::Mat R0, Rd, r;
            const cv::Mat &p0 = single[0].pose[v], &pd = single[d].pose[v];
            cv::Rodrigues(p0.colRange(0, 3), R0);
            cv::Rodrigues(pd.colRange(0, 3), Rd);
            const cv::Mat R = Rd * R0.t();
            const cv::Mat t = pd.colRange(3, 6).t() - R * p0.colRange(3, 6).t();
            cv::Rodrigues(R, r);
            cv::Mat a(1, 6, CV_64F);
            for (int i = 0; i < 3; ++i)
            {
                a.at<double>(0, i) = r.at<double>(i);
                a.at<double>(0, i + 3) = t.at<double>(i);
            }
            all.push_back(a);
            order.push_back(std::make_pair(cv::norm(t), v));
        }
        std::sort(order.begin(), order.end());
        const cv::Mat &a = all[order[nv / 2].second];
        for (int i = 0; i < 6; ++i) s.rel(d)[i] = a.at<double>(0, i);
    }

    // every device is weighted by the noise found in its own calibration
    for (int d = 0; d < nd; ++d) s.setNoise(d, single[d].rms[0]);
    bool ok = s.optimise(numDist(flags), (flags & flagTargetBow) != 0);
    if (ok && (flags & flagFreeForm))
    {
        const int device = p.freeFormDevice < 0 ? nd - 1 : p.freeFormDevice;
        if (device >= nd)
        {
            return "invalid device for the free-form correction";
        }
        s.setFreeForm(device);
        ok = s.optimise(numDist(flags), (flags & flagTargetBow) != 0);
    }
    if (ok && (flags & flagTargetPoints))
    {
        s.setTargetPoints(tolerance);
        ok = s.optimise(numDist(flags), (flags & flagTargetBow) != 0);
    }
    if (!ok)
    {
        return "the joint optimisation did not converge";
    }
    res = s.result();
    return NULL;
}

//-----------------------------------------------------------------------------------------------
/*!
Circular targets: the centre of the ellipse seen by a camera is not the image of the circle centre.
Calculates this shift from the calibration res for circles with the given radius (units of the board).

sources[d] = 0: device d is a camera, the shift is centre of the imaged circle minus image of its centre.
sources[d] > 0: device d is a projector. Its coordinates were read from the phase maps at the ellipse
    centres found by the cameras given as bit mask (1: device 0, 2: device 1, 3: mean of both, ...).
    They belong to the board point below the ellipse centre and not to the circle centre.

shift[d][v]: [nPts x 2] CV_64F, has to be subtracted from the observed points
*/
inline void circleShift(const cv::Mat &board, const Result &res, double radius, const std::vector<int> &sources,
    std::vector<std::vector<cv::Mat> > &shift)
{
    enum { NC = 48 };
    const int nd = (int)res.intr.size(), nv = (int)res.pose.size(), np = board.rows;
    const double h = radius * 1.0e-3;

    // circle centre, two neighbours for the derivatives and NC points on the circle
    cv::Mat obj(np * (NC + 3), 1, CV_64FC3);
    for (int i = 0; i < np; ++i)
    {
        const double x = board.at<double>(i, 0), y = board.at<double>(i, 1);
        cv::Vec3d *o = obj.ptr<cv::Vec3d>(i * (NC + 3));
        o[0] = cv::Vec3d(x, y, 0.0);
        o[1] = cv::Vec3d(x + h, y, 0.0);
        o[2] = cv::Vec3d(x, y + h, 0.0);
        for (int n = 0; n < NC; ++n)
        {
            const double a = 2.0 * CV_PI * n / NC;
            o[3 + n] = cv::Vec3d(x + radius * std::cos(a), y + radius * std::sin(a), 0.0);
        }
    }

    shift.assign(nd, std::vector<cv::Mat>(nv));
    for (int v = 0; v < nv; ++v)
    {
        std::vector<cv::Mat> r(nd), t(nd), onBoard(nd);
        for (int d = 0; d < nd; ++d)
        {
            const cv::Mat &p = res.pose[v], &q = res.rel[d];
            cv::composeRT(p.colRange(0, 3).t(), p.colRange(3, 6).t(), q.colRange(0, 3).t(), q.colRange(3, 6).t(), r[d], t[d]);
        }

        for (int d = 0; d < nd; ++d) // cameras
        {
            if (sources[d]) continue;
            cv::Mat img;
            cv::projectPoints(obj, r[d], t[d], cameraMatrix(res.intr[d]), res.intr[d].colRange(4, NK), img);
            shift[d][v] = cv::Mat(np, 2, CV_64F);
            onBoard[d] = cv::Mat(np, 2, CV_64F);
            for (int i = 0; i < np; ++i)
            {
                const cv::Vec2d *m = img.ptr<cv::Vec2d>(i * (NC + 3));
                double area = 0.0, sx = 0.0, sy = 0.0; // centroid of the imaged circle
                for (int n = 0; n < NC; ++n)
                {
                    const cv::Vec2d a = m[3 + n] - m[0], b = m[3 + (n + 1) % NC] - m[0];
                    const double w = a[0] * b[1] - b[0] * a[1];
                    area += w;
                    sx += (a[0] + b[0]) * w;
                    sy += (a[1] + b[1]) * w;
                }
                sx /= 3.0 * area;
                sy /= 3.0 * area;
                shift[d][v].at<double>(i, 0) = sx;
                shift[d][v].at<double>(i, 1) = sy;

                // the same shift on the board
                const cv::Vec2d jx = (m[1] - m[0]) / h, jy = (m[2] - m[0]) / h;
                const double det = jx[0] * jy[1] - jy[0] * jx[1];
                onBoard[d].at<double>(i, 0) = (sx * jy[1] - sy * jy[0]) / det;
                onBoard[d].at<double>(i, 1) = (sy * jx[0] - sx * jx[1]) / det;
            }
        }

        for (int d = 0; d < nd; ++d) // projectors
        {
            if (!sources[d]) continue;
            shift[d][v] = cv::Mat::zeros(np, 2, CV_64F);
            int num = 0;
            for (int c = 0; c < nd; ++c)
            {
                if (!(sources[d] & (1 << c))) continue;
                cv::Mat pts(2 * np, 1, CV_64FC3), img;
                for (int i = 0; i < np; ++i)
                {
                    const cv::Vec3d x = obj.at<cv::Vec3d>(i * (NC + 3));
                    pts.at<cv::Vec3d>(2 * i) = x;
                    pts.at<cv::Vec3d>(2 * i + 1) = x + cv::Vec3d(onBoard[c].at<double>(i, 0), onBoard[c].at<double>(i, 1), 0.0);
                }
                cv::projectPoints(pts, r[d], t[d], cameraMatrix(res.intr[d]), res.intr[d].colRange(4, NK), img);
                for (int i = 0; i < np; ++i)
                {
                    const cv::Vec2d e = img.at<cv::Vec2d>(2 * i + 1) - img.at<cv::Vec2d>(2 * i);
                    shift[d][v].at<double>(i, 0) += e[0];
                    shift[d][v].at<double>(i, 1) += e[1];
                }
                ++num;
            }
            shift[d][v] = shift[d][v] / (double)num;
        }
    }
}

//-----------------------------------------------------------------------------------------------
/*!
Calibration with circular targets: calibrate, calculate the shift of the ellipse centres from the
result, correct the measured points and calibrate again, until the correction does not change any more.
radius = 0: no correction. sources see circleShift. maxShift: largest correction per device in pixels.
Returns NULL if ok, else an error message
*/
inline const char *calibrateCircles(const Problem &p, int flags, double radius, const std::vector<int> &sources,
    Result &res, std::vector<double> &maxShift)
{
    const int nd = (int)p.obs.size(), nv = (int)p.obs[0].size();
    maxShift.assign(nd, 0.0);
    const char *error = calibrate(p, flags, res);
    if (error || !(radius > 0.0))
    {
        return error;
    }

    if ((int)sources.size() != nd)
    {
        return "one source value per device is needed for the correction of the circle centres";
    }
    for (int d = 0; d < nd; ++d)
    {
        bool ok = sources[d] >= 0 && sources[d] < (1 << nd);
        for (int c = 0; ok && c < nd; ++c)
        {
            if (sources[d] & (1 << c)) ok = sources[c] == 0; // has to be a camera
        }
        if (!ok)
        {
            return "invalid source for the correction of the circle centres: 0 for a camera, for a projector the sum of 1, 2, 4... for the cameras 1, 2, 3...";
        }
    }

    std::vector<std::vector<cv::Mat> > shift, last;
    for (int it = 0; it < 10; ++it)
    {
        circleShift(p.board, res, radius, sources, shift);
        double change = 0.0;
        Problem q;
        q.board = p.board;
        q.freeFormDevice = p.freeFormDevice;
        q.targetTolerance = p.targetTolerance;
        q.obs.assign(nd, std::vector<cv::Mat>(nv));
        for (int d = 0; d < nd; ++d)
        {
            maxShift[d] = 0.0;
            for (int v = 0; v < nv; ++v)
            {
                q.obs[d][v] = p.obs[d][v] - shift[d][v]; // points that are not visible stay NaN
                change = std::max(change, last.empty() ? 1.0 : cv::norm(shift[d][v], last[d][v], cv::NORM_INF));
                for (int i = 0; i < p.board.rows; ++i)
                {
                    const double *s = shift[d][v].ptr<double>(i);
                    maxShift[d] = std::max(maxShift[d], std::sqrt(s[0] * s[0] + s[1] * s[1]));
                }
            }
        }
        if (change < 1.0e-5)
        {
            return NULL;
        }
        error = calibrate(q, flags, res);
        if (error)
        {
            return error;
        }
        last = shift;
    }
    return "the correction of the circle centres did not converge, please check the radius";
}

} // namespace jointCalib

#endif // JOINTCALIB_H
