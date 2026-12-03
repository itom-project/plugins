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

// 2026: the Hermite-patch interpolation (doCalcAMat, doInterpolateCubic/Quintic/Heptic, BMat tables) was removed.
// Its node derivatives came from a 3x3 Scharr filter (x/y cross-talk, sub-pixel bias) and the quintic/heptic
// variants had indexing/initialisation errors. Higher-order interpolation: cubic/quintic/septic B-splines,
// see dicBSpline.h.

#include "dicInterpolation.h"
#include "dicBSpline.h"

#include <cmath>
#include <limits>

extern int NTHREADS;

//----------------------------------------------------------------------------------------------------------------------------------
template<typename _Tp> ito::RetVal doInterpolateLinear(const _Tp* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags)
{
    // Here we have to do the real job
    // we loop over all points, using openmp to speed up a little bit
    int colwise = (flags & 512) > 0;
    int fSize, sSize;

    if (colwise)
    {
        fSize = height;
        sSize = width;
    }
    else
    {
        fSize = width;
        sSize = height;
    }

#if (USEOMP)
#pragma omp parallel num_threads(NTHREADS)
    {
#endif
    float fIdxPos;
    float sIdxPos;
    int sIdx1, sIdx2, fIdx1, fIdx2;
    float DY1, DY2, DX1, DX2;

    //float X1Y1, X2Y1, X1Y2, X2Y2, DX1, DX2, DY1, DY2;
    //int row1, col1, row2, col2;
    //float rowPos, colPos;

#if (USEOMP)
#pragma omp for schedule(guided)
#endif
    for (int npts = 0; npts < numPos; npts++)
    {
        if (colwise)
        {
            fIdxPos = positions[npts * 2 + 1];
            sIdxPos = positions[npts * 2];
        }
        else
        {
            fIdxPos = positions[npts * 2];
            sIdxPos = positions[npts * 2 + 1];
        }

        if ((fIdxPos >= fSize) || (sIdxPos >= sSize) || (fIdxPos < 0) || (sIdxPos < 0)
            || !std::isfinite(fIdxPos) || !std::isfinite(sIdxPos))
        {
            outPtr[npts * stepout] = std::numeric_limits<float>::max();
            outPtr[npts * stepout + 1] = std::numeric_limits<float>::max();
            outPtr[npts * stepout + 2] = std::numeric_limits<float>::max();
            continue;
        }

        if (sIdxPos < (sSize - 1))
        {
            sIdx1 = (int)floor(sIdxPos);
            sIdx2 = sIdx1 + 1;
        }
        else
        {
            sIdx1 = (int)floor(sIdxPos - 1);
            sIdx2 = sIdx1 + 1;
        }

        if (fIdxPos < (fSize - 1))
        {
            fIdx1 = (int)floor(fIdxPos);
            fIdx2 = fIdx1 + 1;
        }
        else
        {
            fIdx1 = (int)floor(fIdxPos - 1);
            fIdx2 = fIdx1 + 1;
        }

        float X1Y1 = inPtr[sIdx1 * stepin + fIdx1];
        float X1Y2 = inPtr[sIdx2 * stepin + fIdx1];
        float X2Y1 = inPtr[sIdx1 * stepin + fIdx2];
        float X2Y2 = inPtr[sIdx2 * stepin + fIdx2];

        if (!std::isfinite(X1Y1) || !std::isfinite(X1Y2) || !std::isfinite(X2Y1) || !std::isfinite(X2Y2))
        {
            //intensVals[ptId] = NPP_MAXABS_32F;
            //outPtr[npts] = std::numeric_limits<_Tp>::max();
            outPtr[npts * stepout] = std::numeric_limits<float>::max();
            outPtr[npts * stepout + 1] = std::numeric_limits<float>::max();
            outPtr[npts * stepout + 2] = std::numeric_limits<float>::max();
            continue;
        }

        if (colwise)
        {
            DY1 = fIdxPos - fIdx1;
            DY2 = fIdx2 - fIdxPos;
            DX1 = sIdxPos - sIdx1;
            DX2 = sIdx2 - sIdxPos;
        }
        else
        {
            DX1 = fIdxPos - fIdx1;
            DX2 = fIdx2 - fIdxPos;
            DY1 = sIdxPos - sIdx1;
            DY2 = sIdx2 - sIdxPos;
        }

        outPtr[npts * stepout] = (X1Y1 * DX2 * DY2 + X2Y1 * DX1 * DY2 + X1Y2 * DX2 * DY1 + X2Y2 * DX1 * DY1);
        outPtr[npts * stepout + 1] = (X2Y1 - X1Y1) + ((X2Y2 + X1Y1) - (X2Y1 + X1Y2)) * DY1;
        outPtr[npts * stepout + 2] = (X1Y2 - X1Y1) + ((X2Y2 + X1Y1) - (X2Y1 + X1Y2)) * DX1;
    }
#if (USEOMP)
    }
#endif

    return ito::retOk;
}

//----------------------------------------------------------------------------------------------------------------------------------
void clearFilterCache(void)
{
    BSplineCache = BSplineCoeffs();
}

//----------------------------------------------------------------------------------------------------------------------------------
template ito::RetVal doInterpolateLinear<unsigned char>(const unsigned char* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
template ito::RetVal doInterpolateLinear<signed char>(const signed char* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
template ito::RetVal doInterpolateLinear<unsigned short>(const unsigned short* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
template ito::RetVal doInterpolateLinear<signed short>(const signed short* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
template ito::RetVal doInterpolateLinear<unsigned int>(const unsigned int* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
template ito::RetVal doInterpolateLinear<signed int>(const signed int* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
template ito::RetVal doInterpolateLinear<float>(const float* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
template ito::RetVal doInterpolateLinear<double>(const double* inPtr, const int width, const int height, const int stepin,
    const float* positions, const int numPos, float* outPtr, const int stepout, const int flags);
