/* ********************************************************************
    Plugin "DIC" for itom software
    URL: http://lccv.ufal.br/
    Copyright (C) 2016, Universidade Federal de Alagoas (UFAL), Brazil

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

/*! \file dicBSpline.cpp
    \brief   Implementation of the B-spline intensity interpolation (prefilter and evaluation), see dicBSpline.h.

    \date 12.2026
*/

#include "dicBSpline.h"

#include <cmath>
#include <limits>
#include <algorithm>

#ifdef USEOPENMP
    #include <omp.h>
#endif

BSplineCoeffs BSplineCache;

namespace
{
    //------------------------------------------------------------------------------------------------------------------------------
    // poles of the B-spline prefilters (Unser 1999, Thevenaz et al. 2000)
    const double POLES3[1] = { -0.26794919243112270 };                                                  // sqrt(3) - 2
    const double POLES5[2] = { -0.43057534709997380, -0.043096288203264650 };
    const double POLES7[3] = { -0.53528043079643820, -0.12255461519232669, -0.0091486948096082770 };

    //------------------------------------------------------------------------------------------------------------------------------
    /*! \brief   Returns the poles of the prefilter of the given (odd) spline degree.
        \param[in]  order   spline degree 3, 5 or 7
        \param[out] poles   pointer to the pole array
        \param[out] npoles  number of poles
        \return     false for an unsupported degree
    */
    bool getPoles(const int order, const double *&poles, int &npoles)
    {
        switch (order)
        {
            case 3:
                poles = POLES3;
                npoles = 1;
                return true;
            case 5:
                poles = POLES5;
                npoles = 2;
                return true;
            case 7:
                poles = POLES7;
                npoles = 3;
                return true;
            default:
                return false;
        }
    }

    //------------------------------------------------------------------------------------------------------------------------------
    /*! \brief   In-place 1D B-spline prefilter with mirror-symmetric (whole-sample) boundaries.
        \detail  For every pole z a causal and an anti-causal first-order recursive filter is applied; the
                 causal filter is initialised by a truncated (or, for short lines, exact) mirror sum.
        \param[in,out] c        line of values, replaced by the spline coefficients
        \param[in]     len      number of values
        \param[in]     stride   distance between two consecutive values in elements
        \param[in]     poles    filter poles
        \param[in]     npoles   number of poles
    */
    void prefilter1D(double *c, const int len, const int stride, const double *poles, const int npoles)
    {
        if (len < 2)
        {
            return;
        }

        double lambda = 1.0;
        for (int k = 0; k < npoles; k++)
        {
            lambda *= (1.0 - poles[k]) * (1.0 - 1.0 / poles[k]);
        }
        for (int n = 0; n < len; n++)
        {
            c[n * stride] *= lambda;
        }

        for (int k = 0; k < npoles; k++)
        {
            const double z = poles[k];
            // causal initialisation
            const int horizon = (int)std::ceil(std::log(1e-12) / std::log(std::fabs(z)));
            double sum;
            if (horizon < len)
            {
                double zn = z;
                sum = c[0];
                for (int n = 1; n < horizon; n++)
                {
                    sum += zn * c[n * stride];
                    zn *= z;
                }
            }
            else
            {
                double zn = z;
                const double iz = 1.0 / z;
                double z2n = std::pow(z, (double)(len - 1));
                sum = c[0] + z2n * c[(len - 1) * stride];
                z2n *= z2n * iz;
                for (int n = 1; n <= len - 2; n++)
                {
                    sum += (zn + z2n) * c[n * stride];
                    zn *= z;
                    z2n *= iz;
                }
                sum /= (1.0 - zn * zn);
            }
            c[0] = sum;
            // causal filter
            for (int n = 1; n < len; n++)
            {
                c[n * stride] += z * c[(n - 1) * stride];
            }
            // anti-causal initialisation and filter
            c[(len - 1) * stride] = (z / (z * z - 1.0)) * (z * c[(len - 2) * stride] + c[(len - 1) * stride]);
            for (int n = len - 2; n >= 0; n--)
            {
                c[n * stride] = z * (c[(n + 1) * stride] - c[n * stride]);
            }
        }
    }

    //------------------------------------------------------------------------------------------------------------------------------
    /*! \brief   Maps an arbitrary index into [0, len - 1] by mirror symmetry (whole-sample, period 2 len - 2).
    */
    inline int mirrorIndex(int i, const int len)
    {
        if (len == 1)
        {
            return 0;
        }
        const int period = 2 * len - 2;
        i = i % period;
        if (i < 0)
        {
            i += period;
        }
        return i < len ? i : period - i;
    }

    //------------------------------------------------------------------------------------------------------------------------------
    /*! \brief   Values of the centred B-spline of degree deg at the arguments a0, a0 - 1, ..., a0 - (count - 1).
        \detail  Uses the recursion M_d(x) = (x M_(d-1)(x) + (d + 1 - x) M_(d-1)(x - 1)) / d of the non-centred
                 uniform B-spline M_d(x) = beta^d(x - (d + 1) / 2) for all integer-spaced arguments at once
                 (no pow calls).
        \param[in]  deg     spline degree (0 ... 7)
        \param[in]  a0      first argument
        \param[in]  count   number of arguments (<= 8)
        \param[out] out     count values
    */
    inline void bsplineWeights(const int deg, const double a0, const int count, double *out)
    {
        const double s0 = a0 + 0.5 * (deg + 1);
        const double fl = std::floor(s0);
        const double t = s0 - fl;                // s0 = t + J
        const int J = (int)fl;
        double m[9];                             // m[j] = M_d(t + j), j = 0 ... d
        m[0] = 1.0;
        for (int d = 1; d <= deg; d++)
        {
            m[d] = 0.0;
            for (int j = d; j >= 0; j--)
            {
                const double left = (j > 0) ? m[j - 1] : 0.0;
                m[j] = ((t + j) * m[j] + (d + 1 - t - j) * left) / d;
            }
        }
        for (int k = 0; k < count; k++)
        {
            const int j = J - k;
            out[k] = (j >= 0 && j <= deg) ? m[j] : 0.0;
        }
    }

    //------------------------------------------------------------------------------------------------------------------------------
    double factorial(const int n)
    {
        double f = 1.0;
        for (int i = 2; i <= n; i++)
        {
            f *= i;
        }
        return f;
    }
} // namespace

//----------------------------------------------------------------------------------------------------------------------------------
double bsplineBasis(const int n, const double x)
{
    const double half = 0.5 * (n + 1);
    if (std::fabs(x) >= half)
    {
        return 0.0;
    }
    double sum = 0.0, binom = 1.0;
    for (int k = 0; k <= n + 1; k++)
    {
        const double t = x + half - k;
        if (t > 0.0)
        {
            sum += ((k & 1) ? -binom : binom) * std::pow(t, n);
        }
        binom = binom * (n + 1 - k) / (k + 1);
    }
    return sum / factorial(n);
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal bsplinePrefilter(const float *img, const int sizex, const int sizey, const int rowStride, const int order, BSplineCoeffs &coeffs)
{
    const double *poles;
    int npoles;
    if (!getPoles(order, poles, npoles))
    {
        return ito::RetVal(ito::retError, 0, "B-spline interpolation: only the degrees 3, 5 and 7 are supported");
    }
    if (img == NULL || sizex < 1 || sizey < 1 || rowStride < sizex)
    {
        return ito::RetVal(ito::retError, 0, "B-spline interpolation: invalid image");
    }

    coeffs.order = order;
    coeffs.sizex = sizex;
    coeffs.sizey = sizey;
    coeffs.c.resize((size_t)sizex * sizey);

    // rows (line buffer in double), result stored in the coefficient type
#ifdef USEOPENMP
    #pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < sizey; y++)
    {
        std::vector<double> line(sizex);
        for (int x = 0; x < sizex; x++)
        {
            line[x] = img[(size_t)y * rowStride + x];
        }
        prefilter1D(line.data(), sizex, 1, poles, npoles);
        for (int x = 0; x < sizex; x++)
        {
            coeffs.c[(size_t)y * sizex + x] = (bspline_coeff_t)line[x];
        }
    }

    // columns
#ifdef USEOPENMP
    #pragma omp parallel for schedule(static)
#endif
    for (int x = 0; x < sizex; x++)
    {
        std::vector<double> line(sizey);
        for (int y = 0; y < sizey; y++)
        {
            line[y] = coeffs.c[(size_t)y * sizex + x];
        }
        prefilter1D(line.data(), sizey, 1, poles, npoles);
        for (int y = 0; y < sizey; y++)
        {
            coeffs.c[(size_t)y * sizex + x] = (bspline_coeff_t)line[y];
        }
    }

    return ito::retOk;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal bsplineInterpolate(const BSplineCoeffs &coeffs, const float *positions, const int numPts, float *res, const int withDerivatives)
{
    if (!coeffs.valid())
    {
        return ito::RetVal(ito::retError, 0, "B-spline interpolation: no valid coefficients, call bsplinePrefilter first");
    }

    const int n = coeffs.order;
    const int sx = coeffs.sizex;
    const int sy = coeffs.sizey;
    const bspline_coeff_t *c = coeffs.c.data();

#ifdef USEOPENMP
    #pragma omp parallel for schedule(static)
#endif
    for (int p = 0; p < numPts; p++)
    {
        const double x = positions[2 * p];
        const double y = positions[2 * p + 1];
        // non-finite or absurd positions (diverged optimisation) -> NaN, also avoids integer overflow below
        if (!std::isfinite(x) || !std::isfinite(y) || std::fabs(x) > 1.0e7 || std::fabs(y) > 1.0e7)
        {
            res[3 * p] = res[3 * p + 1] = res[3 * p + 2] = std::numeric_limits<float>::quiet_NaN();
            continue;
        }

        // support: indices i with |x - i| < (n + 1) / 2
        const int x0 = (int)std::floor(x - 0.5 * (n - 1));
        const int y0 = (int)std::floor(y - 0.5 * (n - 1));
        double wx[8], wy[8], dwx[8], dwy[8];
        int ix[8], iy[8];

        bsplineWeights(n, x - x0, n + 1, wx);
        bsplineWeights(n, y - y0, n + 1, wy);
        if (withDerivatives)
        {
            // d/dx beta^n(a) = beta^(n-1)(a + 1/2) - beta^(n-1)(a - 1/2)
            double p1[8], p2[8];
            bsplineWeights(n - 1, x - x0 + 0.5, n + 1, p1);
            bsplineWeights(n - 1, x - x0 - 0.5, n + 1, p2);
            for (int k = 0; k <= n; k++)
            {
                dwx[k] = p1[k] - p2[k];
            }
            bsplineWeights(n - 1, y - y0 + 0.5, n + 1, p1);
            bsplineWeights(n - 1, y - y0 - 0.5, n + 1, p2);
            for (int k = 0; k <= n; k++)
            {
                dwy[k] = p1[k] - p2[k];
            }
        }
        for (int k = 0; k <= n; k++)
        {
            ix[k] = mirrorIndex(x0 + k, sx);
            iy[k] = mirrorIndex(y0 + k, sy);
        }

        double v = 0.0, gx = 0.0, gy = 0.0;
        for (int j = 0; j <= n; j++)
        {
            const bspline_coeff_t *row = c + (size_t)iy[j] * sx;
            double rv = 0.0, rdx = 0.0;
            for (int k = 0; k <= n; k++)
            {
                rv += wx[k] * row[ix[k]];
                if (withDerivatives)
                {
                    rdx += dwx[k] * row[ix[k]];
                }
            }
            v += wy[j] * rv;
            if (withDerivatives)
            {
                gx += wy[j] * rdx;
                gy += dwy[j] * rv;
            }
        }

        res[3 * p] = (float)v;
        res[3 * p + 1] = withDerivatives ? (float)gx : 0.0f;
        res[3 * p + 2] = withDerivatives ? (float)gy : 0.0f;
    }

    return ito::retOk;
}
