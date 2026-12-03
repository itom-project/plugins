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

/*! \file dicBSpline.h
    \brief   B-spline intensity interpolation of order 3, 5 and 7 for digital image correlation.

    The image is represented by a tensor-product B-spline of odd degree n (3: cubic, 5: quintic, 7: septic)
    which interpolates the pixel values exactly. The spline coefficients are obtained by the recursive
    prefilter of Unser (1999), mirror-symmetric boundary conditions are used. Intensities and their first
    derivatives are then evaluated analytically at arbitrary sub-pixel positions (Thevenaz, Blu & Unser 2000).

    The module replaces the former Hermite-patch interpolation, whose node derivatives were estimated with a
    3x3 Scharr filter (x/y cross-talk and sub-pixel bias of 0.1-0.3 px on fine speckle patterns).

    The module only depends on the C++ standard library and ito::RetVal, so it is used by the itom plugin
    as well as by the Matlab interface (NO_ITOM_BUILD). If USEOPENMP is defined, prefilter and evaluation are
    parallelised with OpenMP.

    References:
    - M. Unser, Splines: a perfect fit for signal and image processing, IEEE Signal Process. Mag. 16(6), 22-38, 1999.
    - P. Thevenaz, T. Blu, M. Unser, Interpolation revisited, IEEE Trans. Med. Imaging 19(7), 739-758, 2000.

    \date 12.2026
*/

#ifndef DICBSPLINE_H
#define DICBSPLINE_H

#include <vector>

#ifdef NO_ITOM_BUILD
    #include "retVal.h"
#else
    #include "common/retVal.h"
#endif

/*! \brief Storage type of the B-spline coefficients.

    float (default if DIC_DOUBLE_PRECISION is not defined) halves the memory of the coefficient image; all
    arithmetic (weights, accumulation, prefilter) is done in double in both cases. Benchmarks showed no speed
    difference; with float storage the interpolated node values deviate by less than 1e-4 gray values.
    The CMake option DIC_DOUBLE_PRECISION (default ON) selects double storage.
*/
#ifdef DIC_DOUBLE_PRECISION
    typedef double bspline_coeff_t;
#else
    typedef float bspline_coeff_t;
#endif

//----------------------------------------------------------------------------------------------------------------------------------
/*! \struct BSplineCoeffs
    \brief  Coefficient image of a tensor-product B-spline (row major) together with its order and size.
*/
struct BSplineCoeffs
{
    BSplineCoeffs() : order(0), sizex(0), sizey(0) {}

    /*! \brief returns true if coefficients for an image are available */
    bool valid() const { return order > 0 && sizex > 0 && sizey > 0 && (int)c.size() == sizex * sizey; }

    int order;                          /*!< spline degree: 3, 5 or 7 (0: no coefficients) */
    int sizex;                          /*!< number of columns of the image */
    int sizey;                          /*!< number of rows of the image */
    std::vector<bspline_coeff_t> c;     /*!< spline coefficients, row major, sizex * sizey values */
};

/*! \brief coefficients of the image last interpolated by doInterpolate (cache, cleared by clearFilterCache) */
extern BSplineCoeffs BSplineCache;

//----------------------------------------------------------------------------------------------------------------------------------
/*! \brief   Calculates the B-spline coefficients of an image.
    \detail  The image is filtered line by line and column by column with the recursive (causal and anti-causal)
             prefilter of the given spline degree using mirror-symmetric boundaries. The resulting spline
             interpolates the image exactly at the pixel centres.
    \param[in]  img         pointer to the first pixel of the image (float32, row major)
    \param[in]  sizex       number of columns
    \param[in]  sizey       number of rows
    \param[in]  rowStride   distance between the first pixels of two consecutive rows in elements (not bytes)
    \param[in]  order       spline degree: 3 (cubic), 5 (quintic) or 7 (septic)
    \param[out] coeffs      resulting coefficient image
    \return     ito::retOk or ito::retError for invalid arguments
    \sa bsplineInterpolate
    \date 12.2026
*/
ito::RetVal bsplinePrefilter(const float *img, const int sizex, const int sizey, const int rowStride, const int order, BSplineCoeffs &coeffs);

//----------------------------------------------------------------------------------------------------------------------------------
/*! \brief   Interpolates intensities (and first derivatives) at sub-pixel positions.
    \detail  Pixel centres are located at integer coordinates (DIC convention, same as the bilinear interpolation
             of the plugin). Positions outside the image are evaluated using the mirror-symmetric continuation of
             the image, non-finite positions and positions beyond +-1e7 result in NaN. The derivatives are the analytic derivatives of the
             spline: d/dx beta^n(x) = beta^(n-1)(x + 1/2) - beta^(n-1)(x - 1/2).
    \param[in]  coeffs           coefficient image calculated by bsplinePrefilter
    \param[in]  positions        numPts pairs (x, y) of positions
    \param[in]  numPts           number of positions
    \param[out] res              3 values per position: intensity, d/dx, d/dy (derivatives are 0 if not requested)
    \param[in]  withDerivatives  0: intensities only, != 0: intensities and first derivatives
    \return     ito::retOk or ito::retError if no valid coefficients are given
    \sa bsplinePrefilter
    \date 12.2026
*/
ito::RetVal bsplineInterpolate(const BSplineCoeffs &coeffs, const float *positions, const int numPts, float *res, const int withDerivatives);

//----------------------------------------------------------------------------------------------------------------------------------
/*! \brief   Centred B-spline basis function of degree n.
    \detail  Explicit formula beta^n(x) = 1/n! sum_k (-1)^k C(n+1, k) (x + (n+1)/2 - k)_+^n. Slow, intended for
             tests and reference calculations; the interpolation uses an equivalent recursion for all weights.
    \param[in]  n   degree (0 ... 7)
    \param[in]  x   argument
    \return     value of beta^n(x)
    \date 12.2026
*/
double bsplineBasis(const int n, const double x);

#endif // DICBSPLINE_H
