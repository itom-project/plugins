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

#include <vector>
#include "dicInterpolation.hu"
// 2026: the CUDA Hermite-cubic interpolation (d_interpolBiCu, h_interpolAMat) was removed together with the
// faulty CPU Hermite interpolation; B-spline interpolation runs on the CPU (dicBSpline.cpp).

struct dImgMat {
    int sizex;
    int sizey;
    int step;
    void *d_ptr;
    void *h_ptr;

    dImgMat() : sizex(0), sizey(0), step(0), d_ptr(NULL), h_ptr(NULL) {}
};

std::vector<struct dImgMat> dImgBuffers;

// Matrices are stored in row-major order:
// M(row, col) = *(M.elements + row * M.stride + col)
/*
template<typename _Tp> class Matrix {
    int width;
    int height;
    size_t step;
    char colWise;
    _Tp* elements;

    Matrix() : width(0), height(0), step(0), colWise(0), elements(NULL) {}
};

template<typename _Tp> class Vector {
    int length;
    _Tp *elements;

    Vector() : length(0), elements(NULL) {}
};
*/
//--------------------------------------------------------------------------------------------------
/*
// Get a matrix element
template<typename _Tp> __device__ float d_GetElement(const Matrix<_Tp> &A, int row, int col)
{
    if (A.colWise)
        return A.elements[row * A.stride + col];
    else
        return A.elements[col * A.stride + row];
}

//--------------------------------------------------------------------------------------------------
// Set a matrix element
template<typename _Tp> __device__ void d_SetElement(Matrix<_Tp> A, int row, int col,
                           _Tp value)
{
    if (A.colWise)
        A.elements[row * A.stride + col] = value;
    else
        A.elements[col * A.stride + row] = value;
}

//--------------------------------------------------------------------------------------------------
// Get the BLOCK_SIZExBLOCK_SIZE sub-matrix Asub of A that is
// located col sub-matrices to the right and row sub-matrices down
// from the upper-left corner of A
 template<typename _Tp> __device__ void d_GetSubMatrix(Matrix<_Tp> &A, int row, int col)
{
    Matrix<_Tp> Asub;
    Asub.width    = BLOCK_SIZE;
    Asub.height   = BLOCK_SIZE;
    Asub.stride   = A.stride;
    if (A.colPri)
        Asub.elements = &A.elements[A.stride * BLOCK_SIZE * row
                                            + BLOCK_SIZE * col];
    else
        Asub.elements = &A.elements[A.stride * BLOCK_SIZE * col
                                            + BLOCK_SIZE * row];
    return;
}
*/

//--------------------------------------------------------------------------------------------------
template<typename _Tp> __global__ void d_interpolBiLi(const float* __restrict__ pts, int numPts,
    const _Tp* __restrict__ imgIn, int width, int height, int step, int colWise, float* __restrict__ intensVals)
{
    int blockId = blockIdx.x + blockIdx.y * gridDim.x;
    int ptId = blockId * (blockDim.x * blockDim.y) + (threadIdx.y * blockDim.x) + threadIdx.x;

    if (ptId < numPts)
    {
        float fIdxPos;
        float sIdxPos;
        int sIdx1, sIdx2, fIdx1, fIdx2;
        int fSize, sSize;
        float DY1, DY2, DX1, DX2;

        if (colWise)
        {
            fIdxPos = pts[ptId * 2 + 1];
            sIdxPos = pts[ptId * 2];
            fSize = height;
            sSize = width;
        }
        else
        {
            fIdxPos = pts[ptId * 2];
            sIdxPos = pts[ptId * 2 + 1];
            fSize = width;
            sSize = height;
        }

        if ((fIdxPos >= fSize) || (sIdxPos >= sSize) || (fIdxPos < 0) || (sIdxPos < 0)
            || !isfinite(fIdxPos) || !isfinite(sIdxPos))
            return;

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

        float X1Y1 = imgIn[sIdx1 * step + fIdx1];
        float X1Y2 = imgIn[sIdx2 * step + fIdx1];
        float X2Y1 = imgIn[sIdx1 * step + fIdx2];
        float X2Y2 = imgIn[sIdx2 * step + fIdx2];

        if (!isfinite(X1Y1) || !isfinite(X1Y2) || !isfinite(X2Y1) || !isfinite(X2Y2))
        {
            //intensVals[ptId] = NPP_MAXABS_32F;
            //outPtr[npts] = std::numeric_limits<_Tp>::max();
            return;
        }

        if (colWise)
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

        intensVals[ptId * 3] = (X1Y1 * DX2 * DY2 + X2Y1 * DX1 * DY2 + X1Y2 * DX2 * DY1 + X2Y2 * DX1 * DY1);
        intensVals[ptId * 3 + 1] = (X2Y1 - X1Y1) + ((X2Y2 + X1Y1) - (X2Y1 + X1Y2)) * DY1;
        intensVals[ptId * 3 + 2] = (X1Y2 - X1Y1) + ((X2Y2 + X1Y1) - (X2Y1 + X1Y2)) * DX1;
    }
}

//--------------------------------------------------------------------------------------------------
template<typename _Tp> ito::RetVal h_interpolBiLi(const _Tp *inPtr, const int sizex, const int sizey, const int stepin,
    const float *positions, const int numPos, float *outPtr, const int stepOut, const int flag)
{
    ito::RetVal retval;

    cudaError_t cerror;
    dim3 dimGrid;
    dim3 dimBlocks;
    static _Tp *dp_img = NULL;
    static const _Tp *hp_img = NULL;
    static int imgSizex = 0, imgSizey = 0;
    float *dp_pts = NULL, *dp_int = NULL;

    if (numPos <= 256)
    {
        int bs = ceil(sqrt(numPos));
        dimBlocks = dim3(bs, bs);
    }
    else
    {
        dimBlocks = dim3(16, 16);
        int ng1 = ceil(sqrt(numPos / 256.0));
        int ng2 = ceil(numPos / (256.0 * ng1));
        dimGrid = dim3(ng1, ng2);
    }

    // maybe we should refine the combination of checks here. In fact unregistering host memory and right afterwards
    // reregistering it does not work. Anyways this actually should not occur, as, when memory size changed the pointer
    // address should change. So there should be no need to do that.
    if ((hp_img == NULL || dp_img == NULL || imgSizex != sizex || imgSizey != sizey || flag & 4) && (hp_img != inPtr))
    {
        if (hp_img != NULL)
        {
            cudaHostUnregister((void*)hp_img);
        }
        cudaHostRegister((void*)inPtr, sizex * sizey * sizeof(_Tp), cudaHostRegisterMapped);
        cudaHostGetDevicePointer(&dp_img, (void*)inPtr, 0);
        if (dp_img == NULL)
        {
            cerror = cudaGetLastError();
            return ito::RetVal(ito::retError, 0, cudaGetErrorString(cerror));
        }

        hp_img = inPtr;
        imgSizex = sizex;
        imgSizey = sizey;
    }

    cudaHostRegister((void*)positions, numPos * 2 * sizeof(float), cudaHostRegisterMapped);
    cudaHostGetDevicePointer(&dp_pts, (void*)positions, 0);
    cudaMalloc((void**)&dp_int, 3 * sizeof(float) * numPos);

    if (flag & 512)
        d_interpolBiLi<_Tp> << <dimGrid, dimBlocks >> >(dp_pts, numPos, dp_img, sizex, sizey, sizey, 1, dp_int);
    else
        d_interpolBiLi<_Tp> << <dimGrid, dimBlocks >> >(dp_pts, numPos, dp_img, sizex, sizey, sizex, 0, dp_int);
    cudaDeviceSynchronize();

    cudaMemcpy(outPtr, dp_int, 3 * sizeof(float) * numPos, cudaMemcpyDeviceToHost);
    if ((cerror = cudaGetLastError()))
        retval += ito::RetVal(ito::retError, 0, cudaGetErrorString(cerror));

    cudaFree(dp_int);
    cudaHostUnregister((void*)positions);
    if (flag & 2 != 2)
    {
        cudaHostUnregister((void*)hp_img);
        hp_img = NULL;
        dp_img = NULL;
        imgSizex = 0;
        imgSizey = 0;
    }
    if ((cerror = cudaGetLastError()))
        return ito::RetVal(ito::retError, 0, cudaGetErrorString(cerror));

    return retval;
}


//--------------------------------------------------------------------------------------------------
ito::RetVal InitCudaDevice(std::vector<int> &devices)
{
    struct cudaDeviceProp prop;
    int numdev;
    cudaThreadExit();
    cudaGetDeviceCount(&numdev);
    if (numdev == 0)
    {
        return -1;
    }

    for (int r = 0; r < numdev; r++)
    {
        cudaGetDeviceProperties(&prop, r);
        if (prop.major >= 1)
        {
            devices.push_back(r);
        }

        if (r == numdev - 1)
        {
            return ito::RetVal(ito::retError, 0, "No CUDA capable device found!\nAborting!\n");
        }
    }

    return ito::retOk;
}

//--------------------------------------------------------------------------------------------------
// template instantiation

template ito::RetVal h_interpolBiLi<unsigned char>(const unsigned char *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);
template ito::RetVal h_interpolBiLi<signed char>(const signed char *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);
template ito::RetVal h_interpolBiLi<unsigned short>(const unsigned short *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);
template ito::RetVal h_interpolBiLi<short>(const short *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);
template ito::RetVal h_interpolBiLi<unsigned long>(const unsigned long *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);
template ito::RetVal h_interpolBiLi<long>(const long *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);
template ito::RetVal h_interpolBiLi<float>(const float *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);
template ito::RetVal h_interpolBiLi<double>(const double *inPtr, const int sizex, const int sizey, const int stepin, const float *positions, const int numPos, float *outPtr, const int stepout, const int flag);

//--------------------------------------------------------------------------------------------------
