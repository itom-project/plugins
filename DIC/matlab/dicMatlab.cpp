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
#include "matlab/dicMatlab.h"
#include "dicInterpolation.h"
#include "dicBSpline.h"
#include <vector>
#include <algorithm>
#include <thread>
#include "dicInterpolation.hu"

#ifdef USECUDA
    bool hasCuda = 1;
#else
    bool hasCuda = 0;
#endif
int NTHREADS = -1;

#ifdef WIN32
#include <Windows.h>

/*
BOOL WINAPI DllMain(
    _In_ HINSTANCE hinstDLL,
    _In_ DWORD     fdwReason,
    _In_ LPVOID    lpvReserved
)
{
}
*/
#endif

#if USECUDA
int cudaInitialized = 0;
std::vector<int> cudaDevices;
#endif

//----------------------------------------------------------------------------------------------------------------------------------
void determineThreadCount()
{
    // try to find out 'optimal' number of threads to use

    unsigned int nthreads = std::thread::hardware_concurrency();
    if (nthreads < 1)
        NTHREADS = 1;
    else
        NTHREADS = nthreads;

    return;
}

//----------------------------------------------------------------------------------------------------------------------------------
extern "C" DLLEXPORT int interpolateBiLi(const float *data, const int sizeX, const int sizeY, const float *pts, const int numPts, float *result, const int flags)
{
    int ret = 0;

    if (NTHREADS < 0)
    {
        determineThreadCount();
    }

    if (data == NULL || result == NULL)
        return -1;

    // interpolation type by flag does not agree with function call
    if ((flags & 112) != 0)
    {
        return -2;
    }

    // checking for cuda
    if (flags & 256)
    {
#ifdef USECUDA
        if (!cudaInitialized)
        {
            ito::RetVal retval = InitCudaDevice(cudaDevices);
            if (!retval.containsError())
                cudaInitialized = 1;
            else
                return -3;
        }

        ito::RetVal retval = h_interpolBiLi<float>(data, sizeX, sizeY, sizeY,
            pts, numPts, result, 3, flags | 512);
#else
        return -3;
#endif
    }
    else
    {
        ito::RetVal retval = doInterpolateLinear<float>(data, sizeX, sizeY, sizeY,
            pts, numPts, result, 3, flags | 512);
    }

    return ret;
}

//----------------------------------------------------------------------------------------------------------------------------------
// B-spline interpolation for MATLAB (column-major data). order: 3, 5 or 7.
// MATLAB stores the sizeY values of a column contiguously, i.e. the buffer is a row-major image of width sizeY
// and height sizeX with x and y exchanged; positions and gradients are swapped accordingly.
static int interpolateBSplineMatlab(const float *data, const int sizeX, const int sizeY, const float *pts, const int numPts,
    float *result, const int order, const int flags)
{
    if (data == NULL || result == NULL || pts == NULL)
        return -1;
    if (flags & 256)
        return -3;      // no CUDA implementation for B-splines
    BSplineCoeffs coeffs;
    std::vector<float> swapped(2 * (size_t)numPts);
    {
        if (bsplinePrefilter(data, sizeY, sizeX, sizeY, order, coeffs).containsError())
            return -4;
        for (int n = 0; n < numPts; n++)
        {
            swapped[2 * n] = pts[2 * n + 1];
            swapped[2 * n + 1] = pts[2 * n];
        }
        if (bsplineInterpolate(coeffs, swapped.data(), numPts, result, flags & 1).containsError())
            return -4;
        for (int n = 0; n < numPts; n++)
            std::swap(result[3 * n + 1], result[3 * n + 2]);
    }
    return 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
extern "C" DLLEXPORT int interpolateBiCu(const float *data, const int sizeX, const int sizeY, const float *pts, const int numPts, float *result, const int flags)
{
    // 2026: cubic B-spline (replaces the faulty Hermite-patch interpolation)
    return interpolateBSplineMatlab(data, sizeX, sizeY, pts, numPts, result, 3, flags);
}

//----------------------------------------------------------------------------------------------------------------------------------
// generic entry: interpolation type from flag bits 4-6: 0 bilinear, 1 cubic, 2 quintic, 3 septic B-spline
extern "C" DLLEXPORT int interpolate(const float *data, const int sizeX, const int sizeY, const float *pts, const int numPts, float *result, const int flags)
{
    if (NTHREADS < 0)
    {
        determineThreadCount();
    }
    const int type = (flags >> 4) & 7;
    if (type == 0)
        return interpolateBiLi(data, sizeX, sizeY, pts, numPts, result, flags & ~112);
    if (type >= 1 && type <= 3)
        return interpolateBSplineMatlab(data, sizeX, sizeY, pts, numPts, result, 2 * type + 1, flags);
    return -2;
}

//----------------------------------------------------------------------------------------------------------------------------------
