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

#define _USE_MATH_DEFINES
#include <math.h>
#include "dicPrivate.h"
#include <vector>
#include "dic.h"

#include "DataObject/dataobj.h"
#include "DataObject/dataObjectFuncs.h"
#include "opencv2/imgproc/imgproc.hpp"

#include <QtCore/QtPlugin>

#include "pluginVersion.h"

extern int NTHREADS;
extern bool hasCuda;

//----------------------------------------------------------------------------------------------------------------------------------
int doCalcCoord(cell *thisCell, cv::Mat *coeffs, ito::DataObject *pts)
{
    if (!coeffs)
        return 0;
    ito::float32 *cptr = (ito::float32*)coeffs->data;
    ito::float32 *ptsPtr = (ito::float32*)pts->rowPtr(0, 0);
    int nrows = thisCell->y1 - thisCell->y0;
    int ncols = thisCell->x1 - thisCell->x0;

    switch (coeffs->rows)
    {
        case 12:
        {
#if (USEOMP)
        #pragma omp parallel num_threads(NTHREADS)
        {
        #pragma omp for schedule(guided)
#endif
            for (int cy = 0; cy < nrows; cy++)
            {
//                ito::float64 dy = (cy - nrows / 2) / (nrows / 2.0), dy2 = dy * dy * 0.5;
                ito::float64 dy = (cy - nrows / 2), dy2 = dy * dy * 0.5;
                for (int cx = 0; cx < ncols; cx++)
                {
//                    ito::float64 dx = (cx - ncols / 2) / (ncols / 2.0), dx2 = dx * dx * 0.5;
                    ito::float64 dx = (cx - ncols / 2), dx2 = dx * dx * 0.5;
                    ptsPtr[(cy * ncols + cx) * 2] = cx + thisCell->x0 + cptr[0] + cptr[2] * dx
                        + cptr[4] * dy + cptr[6] * dx2 + cptr[8] * dy2 + cptr[10] * dx * dy;
                    ptsPtr[(cy * ncols + cx) * 2 + 1] = cy + thisCell->y0 + cptr[1] + cptr[3] * dx
                        + cptr[5] * dy + cptr[7] * dx2 + cptr[9] * dy2 + cptr[11] * dx * dy;
                }
            }
#if (USEOMP)
        }
#endif
        }
        break;

        default:
            return -1;
    }
    return 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal doCalcIntDiff(ito::DataObject *imgInRef, ito::DataObject *imgInDef, ito::DataObject *intDiff, ito::DataObject *gradients, cell *thisCell, cv::Mat *coeffs, int algo, int mode, ito::float64 *intSqrSum = NULL)
{
    ito::RetVal retVal(ito::retOk);
    int csx = thisCell->x1 - thisCell->x0;
    int csy = thisCell->y1 - thisCell->y0;

    ito::DataObject ptVec(csx * csy, 2, ito::tFloat32);
    ito::DataObject intInterpol(csx * csy, 3, ito::tFloat32);

    doCalcCoord(thisCell, coeffs, &ptVec);

    // always calculate interpolation including the derivatives
    retVal += doInterpolate(imgInDef, &ptVec, &intInterpol, algo & 15, mode, 0);
    // set ROI as intInterpol also includes the gradients
    ito::DataObject imgDef;
    intInterpol.at(ito::Range(0, intInterpol.getSize(0)), ito::Range(0, 1)).copyTo(imgDef);
    if (algo & 256)
    {
        // plain SSD: no intensity normalization
        if (intSqrSum)
            *intSqrSum = 1.0;
    }
    else
    {
        retVal += normalizeInt(imgDef, imgDef, intSqrSum);
    }

    *intDiff = *imgInRef - imgDef;
    if (mode & 1)
        *gradients = intInterpol;
    else
        *gradients = ito::DataObject();

    return retVal;
}

//----------------------------------------------------------------------------------------------------------------------------------
int doCalcJacobian(ito::DataObject *imgInRef, ito::DataObject *imgInDef, ito::DataObject *jacobian, ito::DataObject *intDiff, cell *thisCell, cv::Mat *coeffs, int algo)
{
    ito::RetVal retVal(ito::retOk);
    int csx = thisCell->x1 - thisCell->x0;
    int csy = thisCell->y1 - thisCell->y0;
    ito::float64 intDefSqr;

    ito::DataObject ptVec(csx * csy, 2, ito::tFloat32);
    ito::DataObject intInterpol(csx * csy, 3, ito::tFloat32);

    doCalcIntDiff(imgInRef, imgInDef, intDiff, &intInterpol, thisCell, coeffs, algo, 3, &intDefSqr);

    ito::float32 *intDiffPtr = (ito::float32*)intDiff->rowPtr(0, 0);

    jacobian->zeros(12, csx * csy, ito::tFloat32);
    ito::float32 *jacPtr = (ito::float32*)jacobian->rowPtr(0, 0);
    ito::float32 *intGradPtr = (ito::float32*)intInterpol.rowPtr(0, 0);

    int jacLineStp = csx * csy;
#if (USEOMP)
    #pragma omp parallel num_threads(NTHREADS)
    {
    #pragma omp for schedule(guided)
#endif
    for (int cy = 0; cy < csy; cy++)
    {
//        ito::float64 dy = (cy - csy / 2) / (csy / 2.0);
        ito::float64 dy = (cy - csy / 2), dy2 = dy * dy * 0.5;
        for (int cx = 0; cx < csx; cx++)
        {
//            ito::float64 dx = (cx - csx / 2) / (csx / 2.0);
            ito::float64 dx = (cx - csx / 2), dx2 = dx * dx * 0.5;
            int lineStp = csx * cy;
            ito::float64 intFact;
            if (intDefSqr != 0)
                intFact = -2.0 / intDefSqr; // *intDiffPtr[lineStp + cx];
            else
                intFact = -2.0; // *intDiffPtr[lineStp + cx];

            jacPtr[lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 1];
            jacPtr[jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 2];
            jacPtr[2 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 1] * dx;
            jacPtr[3 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 2] * dx;
            jacPtr[4 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 1] * dy;
            jacPtr[5 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 2] * dy;
            jacPtr[6 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 1] * dx2;
            jacPtr[7 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 2] * dx2;
            jacPtr[8 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 1] * dy2;
            jacPtr[9 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 2] * dy2;
            jacPtr[10 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 1] * dx * dy;
            jacPtr[11 * jacLineStp + lineStp + cx] = intFact * intGradPtr[(lineStp + cx) * 3 + 2] * dx * dy;
        }
    }
#if (USEOMP)
    }
#endif

    return 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ const QString DIC::DICDisplacementDoc = QObject::tr("calculate displacement fields between two images");

/*static*/ ito::RetVal DIC::DICDisplacementParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> *paramsOut)
{
    ito::RetVal retval(ito::retOk);
    ito::Param param;
    retval += prepareParamVectors(paramsMand, paramsOpt, paramsOut);
    if (retval.containsError()) return retval;

    paramsMand->append(ito::Param("dObjInRef", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, "2d input reference data field"));
    paramsMand->append(ito::Param("dObjInDef", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, "2d output data field"));
    paramsMand->append(ito::Param("PosXY", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, "displacement positions and subfield sizes"));
    paramsMand->append(ito::Param("disCoeff", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, "output vector with polynomial coefficients for each subfield"));
    paramsMand->append(ito::Param("correlCoeff", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, "output vector with correlation coefficients for each subfield"));

    paramsOpt->append(ito::Param("interpolAlgo", ito::ParamBase::Int | ito::ParamBase::In, 0, 3, 1, "intensity interpolation: 0 bilinear, 1 cubic B-spline, 2 quintic B-spline, 3 septic B-spline"));
    paramsOpt->append(ito::Param("maxIter", ito::ParamBase::Int | ito::ParamBase::In, 0, 10000, 300, "Maximum number of iterations for Levenberg-Marquardt optimization"));
    paramsOpt->append(ito::Param("threshold", ito::ParamBase::Double | ito::ParamBase::In, 1.0, std::numeric_limits<ito::float64>::epsilon(), 1.0e-5, "convergence threshold"));
    paramsOpt->append(ito::Param("initialGuessType", ito::ParamBase::Int | ito::ParamBase::In, 0, 4, 4, "initial guess of displacement field: 0 start values from disCoeff (n x 12) if given, otherwise zeros, 1 use coarse fine search, 2 use coarse fine search with refinement, 3 fft, 4 multi-scale fft"));
    paramsOpt->append(ito::Param("initialGuessRange", ito::ParamBase::Int | ito::ParamBase::In, 0, 10, 5, "range of initial guess search"));
    paramsOpt->append(ito::Param("optimizer", ito::ParamBase::Int | ito::ParamBase::In, 0, 1, 0, "0: Levenberg-Marquardt (Marquardt scaling), 1: Gauss-Newton ('Newton-Raphson', full steps, no damping)"));
    paramsOpt->append(ito::Param("criterion", ito::ParamBase::Int | ito::ParamBase::In, 0, 1, 0, "correlation criterion: 0 ZNSSD (zero-mean normalized SSD), 1 SSD (no intensity normalization)"));
    paramsOpt->append(ito::Param("shapeOrder", ito::ParamBase::Int | ito::ParamBase::In, 1, 2, 2, "order of the subset shape function: 1 affine (6 parameters), 2 quadratic (12 parameters)"));
    paramsOpt->append(ito::Param("status", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, "optional output (int32, one value per subset): number of iterations if converged, negative number of iterations if not converged"));

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ ito::RetVal DIC::DICDisplacement(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    ito::RetVal retVal(ito::retOk);

    ito::DataObject inFieldRef;
    paramsMand->at(0).getVal<ito::DataObject*>()->copyTo(inFieldRef);
    ito::DataObject *inFieldDef = paramsMand->at(1).getVal<ito::DataObject*>();
    ito::DataObject *positionsPtr = paramsMand->at(2).getVal<ito::DataObject*>();
    ito::DataObject *distCoeff = paramsMand->at(3).getVal<ito::DataObject*>();
    ito::DataObject *correlCoeffVec = paramsMand->at(4).getVal<ito::DataObject*>();

    int interpAlgo = paramsOpt->at(0).getVal<int>();
    int maxIter = paramsOpt->at(1).getVal<int>();
    ito::float64 threshold = paramsOpt->at(2).getVal<ito::float64>();
    int guessType = paramsOpt->at(3).getVal<int>();
    int guessRange= paramsOpt->at(4).getVal<int>();
    const int optimizer = paramsOpt->at(5).getVal<int>();
    const bool useSSD = paramsOpt->at(6).getVal<int>() == 1;
    const int nCoeffs = paramsOpt->at(7).getVal<int>() == 1 ? 6 : 12;
    ito::DataObject *statusVec = paramsOpt->at(8).getVal<ito::DataObject*>();
    // bit 256 tells doCalcIntDiff / doCalcJacobian to skip the intensity normalization (SSD)
    if (useSSD)
        interpAlgo |= 256;
    ito::float64 guessCenter[2] = {0, 0};

    if (inFieldRef.getDims() != 2 || inFieldDef->getDims() != 2
        || inFieldRef.getSize(0) != inFieldDef->getSize(0) || inFieldDef->getSize(0) == 0
        || inFieldRef.getSize(1) != inFieldDef->getSize(1) || inFieldDef->getSize(1) == 0)
    {
        retVal += ito::RetVal(ito::retError, 0, tr("Reference and deformed field must have the same size and 2 dimensions!").toLatin1().data());
        return retVal;
    }

    inFieldRef = ito::dObjHelper::squeezeConvertCheck2DDataObject((const ito::DataObject*)&inFieldRef, "dObjInRef", ito::Range::all(), ito::Range::all(), retVal, ito::tFloat32, 0);
    if (retVal.containsError())
        return retVal;

    *inFieldDef = ito::dObjHelper::squeezeConvertCheck2DDataObject((const ito::DataObject*)inFieldDef, "dObjInDef", ito::Range::all(), ito::Range::all(), retVal, ito::tFloat32, 0);
    if (retVal.containsError())
        return retVal;

    ito::DataObject positions = ito::dObjHelper::squeezeConvertCheck2DDataObject((const ito::DataObject*)positionsPtr, "PosXY", ito::Range::all(), ito::Range(4, 4), retVal, ito::tFloat64, 0);
    if (retVal.containsError())
        return retVal;

    // initialGuessType 0: a given disCoeff (n x 12) is used as start value, otherwise zeros
    bool useGivenStart = false;
    if (guessType == 0 && distCoeff->getDims() == 2 && distCoeff->getSize(0) == positions.getSize(0) && distCoeff->getSize(1) == 12)
    {
        ito::DataObject startTmp;
        distCoeff->convertTo(startTmp, ito::tFloat32);
        *distCoeff = startTmp;
        useGivenStart = true;
    }
    if (!useGivenStart)
        distCoeff->zeros(positions.getSize(0), 12, ito::tFloat32);
    correlCoeffVec->zeros(positions.getSize(0), ito::tFloat32);
    if (statusVec)
        statusVec->zeros(positions.getSize(0), 1, ito::tInt32);

    // do a dummy interpolation to cache the interpolation coefficients for the following calls
    ito::DataObject dummyPos, dummyRes;
    dummyPos.zeros(1, 2, ito::tFloat64);
    retVal += doInterpolate(inFieldDef, &dummyPos, &dummyRes, interpAlgo & 15, 0, hasCuda);

    // ------------------------------------------------------------------------------------------
    // Phase 1 (serial): subset geometry, reference patches and initial guess.
    // Phase 2 (parallel over subsets, OpenMP with NTHREADS as in the rest of the plugin): sub-pixel
    // optimisation. The phases are separated because the initial-guess functions create shared views
    // of the full images (reference counting of ito::DataObject is not safe for concurrent release).
    // ------------------------------------------------------------------------------------------
    const int numPos = positions.getSize(0);
    std::vector<cell> cells(numPos);
    std::vector<cv::Mat> startCoeffs(numPos);
    std::vector<char> validCell(numPos, 0);

    // ------------------------------------------------------------------------------------------
    // Initial guess types 3 (FFT, subset size) and 4 (multi-scale FFT): computed in parallel with OpenCV on
    // headers of the raw image buffers (doCalcInitialGuessCV, no shared ito::DataObject).
    // ------------------------------------------------------------------------------------------
    std::vector<ito::float64> guessX(numPos, 0.0), guessY(numPos, 0.0);
    ito::RetVal guessRetVal;
    if (guessType == 3 || guessType == 4)
    {
        const int isx = inFieldRef.getSize(1), isy = inFieldRef.getSize(0);
        const size_t stepRef = (const char*)inFieldRef.rowPtr(0, 1) - (const char*)inFieldRef.rowPtr(0, 0);
        const size_t stepDef = (const char*)inFieldDef->rowPtr(0, 1) - (const char*)inFieldDef->rowPtr(0, 0);
        const cv::Mat refMat(isy, isx, CV_32F, (void*)inFieldRef.rowPtr(0, 0), stepRef);
        const cv::Mat defMat(isy, isx, CV_32F, (void*)inFieldDef->rowPtr(0, 0), stepDef);
#if (USEOMP)
        #pragma omp parallel num_threads(NTHREADS)
        {
#endif
        ito::RetVal threadRet;
#if (USEOMP)
        #pragma omp for schedule(dynamic, 4)
#endif
        for (int nPos = 0; nPos < numPos; nPos++)
        {
            const int cx = (int)positions.at<ito::float64>(nPos, 0), cy = (int)positions.at<ito::float64>(nPos, 1);
            const int hx = (int)(positions.at<ito::float64>(nPos, 2) / 2), hy = (int)(positions.at<ito::float64>(nPos, 3) / 2);
            const cell guessCell(cx, cy, cx - hx, cx + hx + 1, cy - hy, cy + hy + 1);
            ito::float64 est[2] = { 0.0, 0.0 }, cc = 0.0;
            ito::RetVal r = doCalcInitialGuessCV(refMat, defMat, guessCell, guessType == 4, 128, est, cc);
            if (r.containsWarningOrError())
                threadRet = r;
            guessX[nPos] = est[0];
            guessY[nPos] = est[1];
        }
#if (USEOMP)
        #pragma omp critical (dicSSGuessRetVal)
#endif
        {
            if (threadRet.containsWarningOrError())
                guessRetVal = threadRet;
        }
#if (USEOMP)
        }
#endif
        retVal += guessRetVal;
    }

    for (int nPos = 0; nPos < numPos; nPos++)
    {
        int startx = positions.at<ito::float64>(nPos, 0) - positions.at<ito::float64>(nPos, 2) / 2 < 0 ?
            0 : positions.at<ito::float64>(nPos, 0) - positions.at<ito::float64>(nPos, 2) / 2;
        int endx = positions.at<ito::float64>(nPos, 0) + positions.at<ito::float64>(nPos, 2) / 2 + 1 >= inFieldRef.getSize(1) - 1 ?
            inFieldRef.getSize(1) - 1 : positions.at<ito::float64>(nPos, 0) + positions.at<ito::float64>(nPos, 2) / 2 + 1;
        int starty = positions.at<ito::float64>(nPos, 1) - positions.at<ito::float64>(nPos, 3) / 2 < 0 ?
            0 : positions.at<ito::float64>(nPos, 1) - positions.at<ito::float64>(nPos, 3) / 2;
        int endy = positions.at<ito::float64>(nPos, 1) + positions.at<ito::float64>(nPos, 3) / 2 + 1 >= inFieldRef.getSize(0) - 1?
            inFieldRef.getSize(0) - 1 : positions.at<ito::float64>(nPos, 1) + positions.at<ito::float64>(nPos, 3) / 2 + 1;
        cell thisCell(positions.at<ito::float64>(nPos, 0), positions.at<ito::float64>(nPos, 1), startx, endx, starty, endy);

        if (startx < 0 || endx < 0 || startx >= inFieldRef.getSize(1) - 1 || endx >= inFieldRef.getSize(1) - 1
            || starty < 0 || endy < 0 || starty >= inFieldRef.getSize(0) - 1 || endy >= inFieldRef.getSize(0) - 1)
        {
            retVal += ito::RetVal(ito::retWarning, 0, tr("Skipped cell #%1 due to invalid dimensions").arg(nPos).toLatin1().data());
            continue;
        }
        if (startx > endx || starty > endy)
        {
            retVal += ito::RetVal(ito::retError, 0, tr("Error calculating cell coordinates ...").toLatin1().data());
            return retVal;
        }

        ito::float64 correlCoeff;
        const int sizey = endy - starty, sizex = endx - startx;

        // extract reference patch and normalize its intensity values
        ito::DataObject inPatchRef;
        inFieldRef.at(ito::Range(starty, endy), ito::Range(startx, endx)).copyTo(inPatchRef);

        cv::Mat distCoeffCell(12, 1, CV_32F);
        memcpy(distCoeffCell.data, distCoeff->rowPtr(0, nPos), 12 * sizeof(ito::float32));

        if (guessType > 0)
        {
            int guessRangeArr[2] = { guessRange, guessRange };
            if (guessType < 3)
            {
                retVal += normalizeInt(inPatchRef, inPatchRef);
                retVal += doCalcInitialGuess(&inPatchRef, inFieldDef, &thisCell, guessRangeArr, guessType, guessCenter, correlCoeff);
            }
            else
            {
                // types 3 and 4: precomputed in parallel (doCalcInitialGuessCV)
                guessCenter[0] = guessX[nPos];
                guessCenter[1] = guessY[nPos];
                retVal += normalizeInt(inPatchRef, inPatchRef);
            }

            if (retVal.containsError())
                return retVal;
            ((ito::float32*)distCoeffCell.data)[0] = guessCenter[0];
            ((ito::float32*)distCoeffCell.data)[1] = guessCenter[1];
        }
        else
        {
            retVal += normalizeInt(inPatchRef, inPatchRef);
        }

        if (useSSD)
        {
            // the initial guess works on normalized patches, the SSD criterion on raw intensities
            ito::DataObject rawPatch;
            inFieldRef.at(ito::Range(starty, endy), ito::Range(startx, endx)).copyTo(rawPatch);
            inPatchRef = rawPatch;
        }

        int nSizes[2] = { sizex * sizey, 1 };
        inPatchRef = inPatchRef.reshape(2, nSizes);

        thisCell.refInt = inPatchRef;
        cells[nPos] = thisCell;
        startCoeffs[nPos] = distCoeffCell;
        validCell[nPos] = 1;
    }

    // ------------------------------------------------------------------------------------------
    // Phase 2: parallel sub-pixel optimisation
    // ------------------------------------------------------------------------------------------
#if (USEOMP)
    #pragma omp parallel num_threads(NTHREADS)
    {
#endif
    ito::RetVal threadRetVal(ito::retOk);
#if (USEOMP)
    #pragma omp for schedule(dynamic, 4)
#endif
    for (int nPos = 0; nPos < numPos; nPos++)
    {
        if (!validCell[nPos])
            continue;
        ito::RetVal &retVal = threadRetVal;     // per-thread status, merged below
        ito::DataObject jacobian;
        cell &thisCell = cells[nPos];
        ito::DataObject &inPatchRef = thisCell.refInt;
        cv::Mat distCoeffCell = startCoeffs[nPos];
        const int sizey = (int)(thisCell.y1 - thisCell.y0), sizex = (int)(thisCell.x1 - thisCell.x0);
        ito::DataObject intensDiff(sizey, sizex, ito::tFloat32);
        ito::float64 correlCoeff = 0.0;

        // ------------------------------------------------------------------------------------------
        // Gauss-Newton / Levenberg-Marquardt minimisation of C(p) = sum (f_n - g_n(p))^2 (ZNSSD or SSD).
        // jacobian (12 x N) holds 2 * d(residual)/dp, so H = 0.5 * J * J^T is the Gauss-Newton Hessian of C
        // and g = J * r its gradient (both consistently in every iteration).
        // LM uses Marquardt scaling H + mu * diag(H) (robust against the very different scales of the
        // translation, gradient and second order coefficients), solved in double precision.
        // Convergence: an accepted step whose largest displacement change within the subset is below
        // 'threshold' (pixels). Non-converged subsets are reported through the optional 'status' output.
        // (Fixes of 2026: damping no longer accumulates after rejected steps, consistent Hessian scaling,
        //  no false convergence through tiny damped steps, initial damping tau = 1e-3.)
        // ------------------------------------------------------------------------------------------
        const ito::float64 halfX = 0.5 * sizex, halfY = 0.5 * sizey;
        // maximum displacement change of the subset caused by a parameter change
        auto stepSize = [&](const cv::Mat &d) -> ito::float64
        {
            const double *dp = (const double*)d.data;
            ito::float64 sx = std::fabs(dp[0]) + std::fabs(dp[2]) * halfX + std::fabs(dp[4]) * halfY;
            ito::float64 sy = std::fabs(dp[1]) + std::fabs(dp[3]) * halfX + std::fabs(dp[5]) * halfY;
            if (d.rows > 6)
            {
                sx += 0.5 * std::fabs(dp[6]) * halfX * halfX + 0.5 * std::fabs(dp[8]) * halfY * halfY + std::fabs(dp[10]) * halfX * halfY;
                sy += 0.5 * std::fabs(dp[7]) * halfX * halfX + 0.5 * std::fabs(dp[9]) * halfY * halfY + std::fabs(dp[11]) * halfX * halfY;
            }
            return (std::max)(sx, sy);
        };
        auto buildSystem = [&](cv::Mat &H, cv::Mat &g)
        {
            doCalcJacobian(&inPatchRef, inFieldDef, &jacobian, &intensDiff, &thisCell, &distCoeffCell, interpAlgo);
            ito::DataObject HesseObj = jacobian * jacobian.trans() * 0.5;
            ito::DataObject GradObj = jacobian * intensDiff;
            cv::Mat H32 = (*(cv::Mat*)HesseObj.get_mdata()[0])(cv::Range(0, nCoeffs), cv::Range(0, nCoeffs));
            cv::Mat g32 = (*(cv::Mat*)GradObj.get_mdata()[0])(cv::Range(0, nCoeffs), cv::Range::all());
            H32.convertTo(H, CV_64F);
            g32.convertTo(g, CV_64F);
            intensDiff = intensDiff.mul(intensDiff);
            retVal += ito::dObjHelper::meanValue(&intensDiff, correlCoeff, 0);
            correlCoeff *= sizex * sizey;
        };

        cv::Mat H, g;
        buildSystem(H, g);
        bool invalidSystem = !cv::checkRange(H) || !cv::checkRange(g);
        ito::float64 mu = 0.0;
        if (optimizer == 0)
            mu = 1.0e-3;    // tau, relative to diag(H) (Marquardt scaling)

        bool convergence = false;
        int niter = 0;
        ito::float64 damping = 2.0;
        const ito::float64 relCostTol = 1.0e-8;     // relative criterion decrease regarded as negligible
        cv::Mat dCoeff(nCoeffs, 1, CV_64F), Hd;
        while (!convergence && !invalidSystem && niter < maxIter)
        {
            niter++;
            H.copyTo(Hd);
            if (optimizer == 0)
            {
                for (int ni = 0; ni < nCoeffs; ni++)
                    Hd.at<double>(ni, ni) += mu * (std::max)(H.at<double>(ni, ni), 1e-12);
            }
            if (!cv::solve(Hd, -g, dCoeff, cv::DECOMP_CHOLESKY))
                cv::solve(Hd, -g, dCoeff, cv::DECOMP_SVD);

            cv::Mat disCoeffNew;
            distCoeffCell.copyTo(disCoeffNew);
            for (int ni = 0; ni < nCoeffs; ni++)
                disCoeffNew.at<ito::float32>(ni) += (ito::float32)dCoeff.at<double>(ni);

            if (optimizer == 1)
            {
                // Gauss-Newton: always take the full step
                const ito::float64 costOld = correlCoeff;
                disCoeffNew.copyTo(distCoeffCell);
                buildSystem(H, g);
                // converged: small step, or (bilinear interpolation: cost with kinks at the pixel borders) the cost
                // no longer decreases noticeably while the step is already small
                if (stepSize(dCoeff) < threshold
                    || (std::fabs(costOld - correlCoeff) <= relCostTol * costOld && stepSize(dCoeff) < 100.0 * threshold))
                    convergence = true;
                invalidSystem = !cv::checkRange(H) || !cv::checkRange(g);   // diverged (e.g. subset left the image)
                continue;
            }

            // Levenberg-Marquardt: evaluate the step
            ito::DataObject gradDummy;
            ito::float64 correlCoeffNew;
            doCalcIntDiff(&inPatchRef, inFieldDef, &intensDiff, &gradDummy, &thisCell, &disCoeffNew, interpAlgo, 2);
            intensDiff = intensDiff.mul(intensDiff);
            retVal += ito::dObjHelper::meanValue(&intensDiff, correlCoeffNew, 0);
            correlCoeffNew *= sizex * sizey;

            // predicted decrease of the quadratic model: 0.5 * h^T (mu * D * h - g)
            ito::float64 pred = 0.0;
            for (int ni = 0; ni < nCoeffs; ni++)
            {
                const double h = dCoeff.at<double>(ni);
                pred += 0.5 * h * (mu * (std::max)(H.at<double>(ni, ni), 1e-12) * h - g.at<double>(ni));
            }
            const ito::float64 ro = (pred > 0 && std::isfinite(correlCoeffNew)) ? (correlCoeff - correlCoeffNew) / pred : -1.0;
            if (ro > 0)
            {
                disCoeffNew.copyTo(distCoeffCell);
                // converged: small step, or negligible relative decrease of the criterion with an already small step
                // (bilinear interpolation: the criterion has kinks at the pixel borders, the step may not get smaller)
                if (stepSize(dCoeff) < threshold
                    || ((correlCoeff - correlCoeffNew) <= relCostTol * correlCoeff && stepSize(dCoeff) < 100.0 * threshold))
                    convergence = true;
                buildSystem(H, g);
                invalidSystem = !cv::checkRange(H) || !cv::checkRange(g);
                mu *= (std::max)(1.0 / 3.0, 1.0 - std::pow(2.0 * ro - 1.0, 3.0));
                damping = 2.0;
            }
            else
            {
                // rejected step: converged if the undamped Gauss-Newton step is already below the threshold
                // (minimum reached within numerical precision); otherwise increase the damping
                cv::Mat d0, H0 = H + cv::Mat::eye(nCoeffs, nCoeffs, CV_64F) * 1e-12;
                const bool gnOk = cv::solve(H0, -g, d0, cv::DECOMP_CHOLESKY);
                if (gnOk && stepSize(d0) < threshold)
                {
                    convergence = true;
                    break;
                }
                mu *= damping;
                damping *= 2.0;
                if (mu > 1.0e12)
                {
                    // stagnation: no further decrease of the criterion possible. Regarded as converged if the
                    // undamped step is small (minimum at a kink of the bilinear criterion or at the floating point
                    // resolution of the criterion), otherwise reported as not converged.
                    if (gnOk && stepSize(d0) < 100.0 * threshold)
                        convergence = true;
                    break;
                }
            }
        }
        if (statusVec)
            statusVec->at<ito::int32>(nPos, 0) = convergence ? niter : -niter;
        memcpy(distCoeff->rowPtr(0, nPos), distCoeffCell.data, 12 * sizeof(ito::float32));
        ((ito::float32*)correlCoeffVec->rowPtr(0, 0))[nPos] = correlCoeff;
        thisCell.refInt = ito::DataObject();     // free the patch memory early
    }
#if (USEOMP)
    #pragma omp critical (dicSSRetVal)
#endif
    {
        if (threadRetVal.containsWarningOrError())
            retVal += threadRetVal;
    }
#if (USEOMP)
    }
#endif


    // clean up cached interpolation coefficients to free memory
    clearFilterCache();

    return retVal;
}

//----------------------------------------------------------------------------------------------------------------------------------
