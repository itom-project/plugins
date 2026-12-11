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

#include "dicPrivate.h"
#include <limits>
#include "dic.h"
#include <qvector.h>
#include "DataObject/dataObjectFuncs.h"

#include "Eigen/SparseCore"
#include "Eigen/SparseLU"
#include "Eigen/SparseCholesky"

#include <vector>

extern int NTHREADS;

//----------------------------------------------------------------------------------------------------------------------------------
int doCalcCoordFF(cell *thisCell, Eigen::VectorXd *coeffMat, ito::DataObject *pts, ito::DataObject *coeffsDer, const int numcoeff)
{
    if (!coeffMat || !thisCell || !pts)
        return 0;
    ito::float64 *cptr = (ito::float64*)coeffMat->data();
    ito::float64 *ptsPtr = (ito::float64*)pts->rowPtr(0, 0);
    ito::float64 *cdPtr = (ito::float64*)coeffsDer->rowPtr(0, 0);
    int nrows = thisCell->y1 - thisCell->y0;
    int ncols = thisCell->x1 - thisCell->x0;

    switch (numcoeff)
    {
        // Q4 Element
        case 4:
        {
#if (USEOMP)
#pragma omp parallel num_threads(NTHREADS)
        {
#pragma omp for schedule(guided)
#endif
            for (int cy = 0; cy < nrows; cy++)
            {
//                ito::float64 dy = (cy - nrows / 2) / nrows;
                for (int cx = 0; cx < ncols; cx++)
                {
                    // 1.0 * makes calculation float otherwise it is int
//                    ito::float64 dx = (cx - ncols / 2) / ncols;
                    // Q4 shape functions. The nodes of a cell lie at x0 / x1 and y0 / y1, where x1 (y1) is the first
                    // pixel of the neighbouring cell (shared node, also the coordinate reported in disCoeff).
                    // 2026: n1..n3 used (ncols - 1), (nrows - 1) and n4 used ncols, nrows -> the shape functions did
                    // not sum to 1 and the nodes were placed inconsistently (1 px offset between neighbouring cells).
                    ito::float64 n1 = 1.0 * (ncols - cx) * (nrows - cy) / nrows / ncols;
                    ito::float64 n2 = 1.0 * cx * (nrows - cy) / nrows / ncols;
                    ito::float64 n3 = 1.0 * (ncols - cx) * cy / nrows / ncols;
                    ito::float64 n4 = 1.0 * cx * cy / nrows / ncols;

                    cdPtr[(cy * ncols + cx) * 8] = n1;
                    cdPtr[(cy * ncols + cx) * 8 + 2] = n2;
                    cdPtr[(cy * ncols + cx) * 8 + 4] = n3;
                    cdPtr[(cy * ncols + cx) * 8 + 6] = n4;
                    cdPtr[(cy * ncols + cx) * 8 + 1] = n1;
                    cdPtr[(cy * ncols + cx) * 8 + 3] = n2;
                    cdPtr[(cy * ncols + cx) * 8 + 5] = n3;
                    cdPtr[(cy * ncols + cx) * 8 + 7] = n4;

                    ptsPtr[(cy * ncols + cx) * 2] = cx + thisCell->x0
                        + cdPtr[(cy * ncols + cx) * 8] * cptr[thisCell->nodes[0] * 2]
                        + cdPtr[(cy * ncols + cx) * 8 + 2] * cptr[thisCell->nodes[1] * 2]
                        + cdPtr[(cy * ncols + cx) * 8 + 4] * cptr[thisCell->nodes[2] * 2]
                        + cdPtr[(cy * ncols + cx) * 8 + 6] * cptr[thisCell->nodes[3] * 2];
                    ptsPtr[(cy * ncols + cx) * 2 + 1] = cy + thisCell->y0
                        + cdPtr[(cy * ncols + cx) * 8 + 1] * cptr[thisCell->nodes[0] * 2 + 1]
                        + cdPtr[(cy * ncols + cx) * 8 + 3] * cptr[thisCell->nodes[1] * 2 + 1]
                        + cdPtr[(cy * ncols + cx) * 8 + 5] * cptr[thisCell->nodes[2] * 2 + 1]
                        + cdPtr[(cy * ncols + cx) * 8 + 7] * cptr[thisCell->nodes[3] * 2 + 1];

                    /*
                    ptsPtr[(cy * ncols + cx) * 2] = cx + thisCell->x0
                        + cptr[thisCell->nodes[0]] * n1 + cptr[thisCell->nodes[1]] * n2
                        + cptr[thisCell->nodes[2]] * n3 + cptr[thisCell->nodes[3]] * n4;
                    ptsPtr[(cy * ncols + cx) * 2 + 1] = cy + thisCell->y0
                        + cptr[thisCell->nodes[4]] * n1 + cptr[thisCell->nodes[5]] * n2
                        + cptr[thisCell->nodes[6]] * n3 + cptr[thisCell->nodes[7]] * n4;
                    */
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
// mode:
//      Bit  Dez
//        0   1     calculate derivatives
//        1   2     keep image
ito::RetVal doCalcIntDiffFF(ito::DataObject *imgInDef, ito::DataObject *intDiff, ito::DataObject *gradients,
    ito::DataObject *coeffsDer, cell *thisCell, Eigen::VectorXd *coeffs, const int flags, const int mode, const int numcoeff, ito::float64 *intSqrSum = NULL)
{
    ito::RetVal retVal(ito::retOk);
    int csx = thisCell->x1 - thisCell->x0;
    int csy = thisCell->y1 - thisCell->y0;

    ito::DataObject ptVec(csx * csy, 2, ito::tFloat64);
    ito::DataObject intInterpol(csx * csy, 3, ito::tFloat64);
    ito::DataObject coeffDerivatives;

    doCalcCoordFF(thisCell, coeffs, &ptVec, coeffsDer, numcoeff);

    // always calculate interpolation including the derivatives
    retVal += doInterpolate(imgInDef, &ptVec, &intInterpol, flags & 15, mode, 0);
    // set ROI as intInterpol also includes the gradients
    ito::DataObject imgDef;
    intInterpol.at(ito::Range(0, intInterpol.getSize(0)), ito::Range(0, 1)).copyTo(imgDef);
    if (flags & 256)
    {
        // plain SSD: no intensity normalization
        if (intSqrSum)
            *intSqrSum = 1.0;
    }
    else
    {
        retVal += normalizeInt(imgDef, imgDef, intSqrSum);
    }

    *intDiff = thisCell->refInt - imgDef;
//    imgDef.copyTo(*intDiff);
//    thisCell->refInt.copyTo(*intDiff);
//    *intDiff = ptVec;
//    *intDiff = imgDef - thisCell->refInt;
//    *intDiff = ptVec;
    if (mode & 1)
        *gradients = intInterpol;

    return retVal;
}

//----------------------------------------------------------------------------------------------------------------------------------
/*! \brief   Assembles the Gauss-Newton system of the global (finite element) DIC problem.
    \detail  SMat is the Gauss-Newton Hessian and RVec the gradient of the summed (ZNSSD or SSD) criterion with
             respect to the nodal displacements; correlCoeff returns the summed criterion.
             2026: the element contributions are computed in parallel over the cells (OpenMP, NTHREADS) as dense
             element matrices and assembled once with setFromTriplets (formerly SMat.coeffRef for every pixel and
             dof pair, serial). The cells are accessed read-only (QVector::at, no detach).
    \param[in]  imgInRef     reference image (unused, kept for the interface)
    \param[in]  imgInDef     deformed image (float32)
    \param[out] SMat         Gauss-Newton Hessian (2 * totNumNodes square)
    \param[out] RVec         gradient (2 * totNumNodes)
    \param[in]  cells        cells with node numbers and normalized reference intensities
    \param[in]  coeffs       current nodal displacements (u0, v0, u1, v1, ...)
    \param[out] correlCoeff  summed criterion of all cells
    \param[in]  totNumNodes  number of nodes
    \param[in]  flags        interpolation (bits 0-3), cell type (bits 4-7), SSD (bit 8)
    \return     0
*/
int doCalcSMatRVecFF(ito::DataObject *imgInRef, ito::DataObject *imgInDef, Eigen::SparseMatrix<double> &SMat, Eigen::VectorXd &RVec,
    QVector<cell> *cells, Eigen::VectorXd *coeffs, ito::float64 *correlCoeff, const int totNumNodes, const int flags)
{
    int nnodes = 4;
    if (((flags >> 4) & 15) == 1)          // Q8 elements -> 8 nodes per cell
    {
        nnodes = 8;
    }
    else if (((flags >> 4) & 15) == 2)     // ANCF elements -> 4 nodes, 2 center coords per cell
    {
        nnodes = 6;
    }
    else if (((flags >> 4) & 15) == 3)     // 3D elements -> 4 nodes, center and defocus per cell
    {
        nnodes = 5;
    }

    const int ndof = 2 * nnodes;
    const int ncells = cells->length();
    std::vector<double> Ke((size_t)ncells * ndof * ndof, 0.0);
    std::vector<double> Fe((size_t)ncells * ndof, 0.0);
    std::vector<double> Ce(ncells, 0.0);

#if (USEOMP)
    #pragma omp parallel for num_threads(NTHREADS) schedule(dynamic, 2)
#endif
    for (int nc = 0; nc < ncells; nc++)
    {
        cell *thisCell = const_cast<cell*>(&cells->at(nc));
        const int csy = (int)(thisCell->y1 - thisCell->y0);
        const int csx = (int)(thisCell->x1 - thisCell->x0);
        const int npx = csy * csx;
        ito::float64 intDefSqr = 1.0;
        ito::DataObject intInterpol(npx, 3, ito::tFloat64);
        ito::DataObject coeffsDer, intDiff;
        coeffsDer.zeros(npx, ndof, ito::tFloat64);
        intDiff.zeros(csy, csx, ito::tFloat64);

        doCalcIntDiffFF(imgInDef, &intDiff, &intInterpol, &coeffsDer, thisCell, coeffs, flags, 3, nnodes, &intDefSqr);

        // intensity differences and gradients are float32 after the interpolation
        ito::DataObject diffF, gradF;
        intDiff.convertTo(diffF, ito::tFloat32);
        intInterpol.convertTo(gradF, ito::tFloat32);
        const ito::float32 *intDiffPtr = (const ito::float32*)diffF.rowPtr(0, 0);
        const ito::float32 *intGradPtr = (const ito::float32*)gradF.rowPtr(0, 0);
        const ito::float64 *coeffsDerPtr = (const ito::float64*)coeffsDer.rowPtr(0, 0);

        double *K = &Ke[(size_t)nc * ndof * ndof];
        double *F = &Fe[(size_t)nc * ndof];
        const double fF = -2.0 / intDefSqr;
        const double fK = 2.0 / (intDefSqr * intDefSqr);
        double w[16];
        double crit = 0.0;
        for (int p = 0; p < npx; p++)
        {
            const double r = intDiffPtr[p];
            crit += r * r;
            // w_a = dG/dx' * N_a (x dof) or dG/dy' * N_a (y dof)
            for (int a = 0; a < ndof; a++)
            {
                w[a] = intGradPtr[p * 3 + 1 + (a & 1)] * coeffsDerPtr[(size_t)p * ndof + a];
                F[a] += fF * r * w[a];
            }
            for (int a = 0; a < ndof; a++)
            {
                for (int c = a; c < ndof; c++)
                {
                    K[a * ndof + c] += fK * w[a] * w[c];
                }
            }
        }
        for (int a = 0; a < ndof; a++)
        {
            for (int c = 0; c < a; c++)
            {
                K[a * ndof + c] = K[c * ndof + a];
            }
        }
        Ce[nc] = crit;
    }

    // assembly
    std::vector<Eigen::Triplet<double> > triplets;
    triplets.reserve((size_t)ncells * ndof * ndof);
    RVec = Eigen::VectorXd::Zero(2 * totNumNodes);
    *correlCoeff = 0.0;
    for (int nc = 0; nc < ncells; nc++)
    {
        const cell &thisCell = cells->at(nc);
        const double *K = &Ke[(size_t)nc * ndof * ndof];
        const double *F = &Fe[(size_t)nc * ndof];
        for (int a = 0; a < ndof; a++)
        {
            const int ga = thisCell.nodes[a / 2] * 2 + (a & 1);
            RVec(ga) += F[a];
            for (int c = 0; c < ndof; c++)
            {
                const int gc = thisCell.nodes[c / 2] * 2 + (c & 1);
                triplets.push_back(Eigen::Triplet<double>(ga, gc, K[a * ndof + c]));
            }
        }
        *correlCoeff += Ce[nc];
    }
    SMat = Eigen::SparseMatrix<double>(2 * totNumNodes, 2 * totNumNodes);
    SMat.setFromTriplets(triplets.begin(), triplets.end());     // duplicates are summed

    return 0;
}

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ const QString DIC::DICDisplacementFFDoc = QObject::tr("calculate full field displacement between two images, \
in synthesis from: 'Finite element formulation for a digital image correlation method', \
Yaofeng Sun, John H.L.Pang, Chee Khuen Wong and Fei Su, \
Applied Optics 44(34), 2005 \
and \
'Mesh-based digital image correlation method using higher order isoparametric elements', \
Shaopeng Ma, Zilong Zhao and Xian Wang, \
Journal of Strain Analysis 47(3), 2012");

/*static*/ ito::RetVal DIC::DICDisplacementFFParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> *paramsOut)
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
    paramsOpt->append(ito::Param("initialGuessType", ito::ParamBase::Int | ito::ParamBase::In, 0, 4, 4, "initial guess of displacement field: 0 fill with zeros, 1 use coarse fine search, 2 use coarse fine search with refinement, 3 fft, 4 multi-scale fft"));
    paramsOpt->append(ito::Param("initialGuessRange", ito::ParamBase::Int | ito::ParamBase::In, 0, 10, 5, "range of initial guess search"));
    paramsOpt->append(ito::Param("cellType", ito::ParamBase::Int | ito::ParamBase::In, 0, 3, 0, "cell type used for calculation, 0: Q4, 1: Q8, 2: ANCF, 3: 3D (currently only Q4 node numbering is implemented)"));
    paramsOpt->append(ito::Param("optimizer", ito::ParamBase::Int | ito::ParamBase::In, 0, 1, 0, "0: Levenberg-Marquardt (Marquardt scaling), 1: Gauss-Newton ('Newton-Raphson', full steps, no damping)"));
    paramsOpt->append(ito::Param("criterion", ito::ParamBase::Int | ito::ParamBase::In, 0, 1, 0, "correlation criterion: 0 ZNSSD (zero-mean normalized SSD per element), 1 SSD (no intensity normalization)"));
    paramsOpt->append(ito::Param("status", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, "optional output (int32 1x1): number of iterations if converged, negative number of iterations if not converged"));

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ ito::RetVal DIC::DICDisplacementFF(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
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
    int guessRange = paramsOpt->at(4).getVal<int>();
    int cellType = paramsOpt->at(5).getVal<int>();
    const int optimizer = paramsOpt->at(6).getVal<int>();
    const bool useSSD = paramsOpt->at(7).getVal<int>() == 1;
    ito::DataObject *statusObj = paramsOpt->at(8).getVal<ito::DataObject*>();
    if (cellType != 0)
    {
        retVal += ito::RetVal(ito::retError, 0, tr("Only Q4 elements (cellType 0) are currently implemented").toLatin1().data());
        return retVal;
    }
    ito::float64 guessCenter[2] = { 0, 0 };
    Eigen::VectorXd distCoeffVec, distCoeffVecNew;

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

    // get number of cells per line
    int ncellsx = 1, ncellsy = 0, np = 0;
    while (np + 1 < positions.getSize(0) && positions.at<ito::float64>(np, 1) == positions.at<ito::float64>(np + 1, 1))
    {
        ncellsx++;
        np++;
    }

    ncellsy = positions.getSize(0) / ncellsx;
    if (ncellsx * ncellsy != positions.getSize(0))
    {
        retVal += ito::RetVal(ito::retError, 0, tr("Error determining cell grid size").toLatin1().data());
        return retVal;
    }

    int numcoeff = 0, flags = interpAlgo;
    // bit 256: no intensity normalization (SSD)
    if (useSSD)
        flags |= 256;
    if (cellType == 0) // Q4
    {
        numcoeff = 4;
        flags |= 0 << 4;
        distCoeff->zeros((ncellsx + 1) * (ncellsy + 1) * 2, 1, ito::tFloat64);
        distCoeffVec = Eigen::VectorXd::Zero((ncellsx + 1) * (ncellsy + 1) * 2, 1);
    }
    else if (cellType == 1) // Q8
    {
        numcoeff = 8;
        flags |= 1 << 4;
        distCoeff->zeros((ncellsx + 1) * (ncellsy + 1) * 2, 1, ito::tFloat64);
        distCoeffVec = Eigen::VectorXd::Zero((ncellsx + 1) * (ncellsy + 1) * 2, 1);
    }
    else if (cellType == 2) // ANCF
    {
        numcoeff = 6;
        flags |= 2 << 4;
        distCoeff->zeros((ncellsx + 1) * (ncellsy + 1) * 2, 1, ito::tFloat64);
        distCoeffVec = Eigen::VectorXd::Zero((ncellsx + 1) * (ncellsy + 1) * 2, 1);
    }
    else if (cellType == 3) // 3D
    {
        numcoeff = 5;
        flags |= 3 << 4;
        distCoeff->zeros((ncellsx + 1) * (ncellsy + 1) * 2, 1, ito::tFloat64);
        distCoeffVec = Eigen::VectorXd::Zero((ncellsx + 1) * (ncellsy + 1) * 2, 1);
    }
    else
    {
        retVal += ito::RetVal(ito::retError, 0, tr("unknown field type!").toLatin1().data());
        return retVal;
    }

    correlCoeffVec->zeros((ncellsx + 1) * (ncellsy + 1), ito::tFloat64);

    // do a dummy interpolation to cache the interpolation coefficients for the following calls
    ito::DataObject dummyPos, dummyRes;
    dummyPos.zeros(1, 2, ito::tFloat64);
    retVal += doInterpolate(inFieldDef, &dummyPos, &dummyRes, flags & 15, 1, 0);

//    ito::DataObject SMat, RVec;
    Eigen::SparseMatrix<double> SMat;
    Eigen::VectorXd RVec, dCoeffVec;

    // we could run the check on the node positions here or we put it into the calculation method of the Jacobian matrix ...
    // need to define this
    QVector<cell> cells;
//    ito::float64 *distCoeffPtr = (ito::float64*)distCoeff->rowPtr(0, 0);
    cells.resize(ncellsx * ncellsy);

    // initial guess types 3 / 4: parallel OpenCV cross-correlation per cell (doCalcInitialGuessCV)
    const int numPosFF = positions.getSize(0);
    std::vector<ito::float64> guessX(numPosFF, 0.0), guessY(numPosFF, 0.0);
    if (guessType == 3 || guessType == 4)
    {
        const int isx = inFieldRef.getSize(1), isy = inFieldRef.getSize(0);
        const size_t stepRef = (const char*)inFieldRef.rowPtr(0, 1) - (const char*)inFieldRef.rowPtr(0, 0);
        const size_t stepDef = (const char*)inFieldDef->rowPtr(0, 1) - (const char*)inFieldDef->rowPtr(0, 0);
        const cv::Mat refMat(isy, isx, CV_32F, (void*)inFieldRef.rowPtr(0, 0), stepRef);
        const cv::Mat defMat(isy, isx, CV_32F, (void*)inFieldDef->rowPtr(0, 0), stepDef);
#if (USEOMP)
        #pragma omp parallel for num_threads(NTHREADS) schedule(dynamic, 4)
#endif
        for (int nPos = 0; nPos < numPosFF; nPos++)
        {
            const int sx = (int)positions.at<ito::float64>(nPos, 2), sy = (int)positions.at<ito::float64>(nPos, 3);
            const int x0 = (int)positions.at<ito::float64>(nPos, 0) - sx / 2;
            const int y0 = (int)positions.at<ito::float64>(nPos, 1) - sy / 2;
            const cell guessCell(positions.at<ito::float64>(nPos, 0), positions.at<ito::float64>(nPos, 1), x0, x0 + sx, y0, y0 + sy);
            ito::float64 est[2] = { 0.0, 0.0 }, cc = 0.0;
            doCalcInitialGuessCV(refMat, defMat, guessCell, guessType == 4, 128, est, cc);
            guessX[nPos] = est[0];
            guessY[nPos] = est[1];
        }
    }

    for (int nPos = 0; nPos < positions.getSize(0); nPos++)
    {
        // 2026: integer cell bounds. Before, the bounds were computed from the float64 positions: for odd cell
        // sizes cx - size/2 (e.g. 96 - 16.5) was truncated to 79 and cx + size/2 + 1 to 113, i.e. cells were one pixel
        // wider than their spacing and overlapped, so a node shared by two cells sat at two positions 1 px apart
        // (constant bias of ~0.4 px * strain). Now a cell spans [cx - size/2, cx - size/2 + size) with integer
        // division; with cell spacing = cell size neighbouring cells share their boundary nodes exactly.
        const int cellSizeX = (int)positions.at<ito::float64>(nPos, 2);
        const int cellSizeY = (int)positions.at<ito::float64>(nPos, 3);
        int startx = (int)positions.at<ito::float64>(nPos, 0) - cellSizeX / 2;
        int endx = startx + cellSizeX;
        int starty = (int)positions.at<ito::float64>(nPos, 1) - cellSizeY / 2;
        int endy = starty + cellSizeY;
        startx = (std::max)(startx, 0);
        starty = (std::max)(starty, 0);
        endx = (std::min)(endx, (int)inFieldRef.getSize(1) - 1);
        endy = (std::min)(endy, (int)inFieldRef.getSize(0) - 1);
        cells[nPos] = cell(positions.at<ito::float64>(nPos, 0), positions.at<ito::float64>(nPos, 1), startx, endx, starty, endy);
        if (cellType == 0) // Q4
        {
            cells[nPos].nodes[0] = nPos / ncellsx + nPos;
            cells[nPos].nodes[1] = nPos / ncellsx + nPos + 1;
            cells[nPos].nodes[2] = nPos / ncellsx + nPos + (ncellsx + 1);
            cells[nPos].nodes[3] = nPos / ncellsx + nPos + (ncellsx + 1) + 1;
        }

        if (startx < 0 || endx < 0 || startx >= inFieldRef.getSize(1) - 1 || endx >= inFieldRef.getSize(1) - 1
            || starty < 0 || endy < 0 || starty >= inFieldRef.getSize(0) - 1 || endy >= inFieldRef.getSize(0) - 1)
        {
            // full-field DIC needs every element of the mesh: a cell touching or leaving the image would leave
            // its nodes without data (empty patches -> OpenCV exception in the assembly). Error instead of skip.
            retVal += ito::RetVal(ito::retError, 0, tr("Cell #%1 (x %2..%3, y %4..%5) lies outside the image or touches its last row/column; "
                "the mesh needs a margin of at least one pixel").arg(nPos).arg(startx).arg(endx).arg(starty).arg(endy).toLatin1().data());
            return retVal;
        }
        if (startx > endx || starty > endy)
        {
            retVal += ito::RetVal(ito::retError, 0, tr("Error calculating cell coordinates ...").toLatin1().data());
            return retVal;
        }

        // normalize intensities of ZOEs
        ito::DataObject inPatchRef;
        // TODO: using shallow copies of reference image did not work, needs checking
        inFieldRef.at(ito::Range(starty, endy), ito::Range(startx, endx)).copyTo(cells[nPos].refInt);
        int newdim[2] = {(endy - starty) * (endx - startx), 1};

        if (guessType > 0)
        {
            int guessRangeArr[2] = { guessRange, guessRange };
            ito::float64 correlCoeff;
            if (guessType < 3)
            {
                retVal += normalizeInt(cells[nPos].refInt, cells[nPos].refInt);
                retVal += doCalcInitialGuess(&cells[nPos].refInt, inFieldDef, &cells[nPos], guessRangeArr, guessType, guessCenter, correlCoeff);
            }
            else
            {
                // types 3 and 4: precomputed in parallel (doCalcInitialGuessCV)
                guessCenter[0] = guessX[nPos];
                guessCenter[1] = guessY[nPos];
                retVal += normalizeInt(cells[nPos].refInt, cells[nPos].refInt);
            }
            if (retVal.containsError())
                return retVal;

            // Q4
            if (cellType == 0)
            {
                for (int nn = 0; nn < numcoeff; nn++)
                {
                    // last or first line of nodes
                    if (cells[nPos].nodes[nn] < (ncellsx + 1) || cells[nPos].nodes[nn] >= ncellsy * (ncellsx + 1))
                    {
                        // first or last node in line
                        if (cells[nPos].nodes[nn] % (ncellsx + 1) == 0 || cells[nPos].nodes[nn] % (ncellsx + 1) == ncellsx)
                        {
                            distCoeffVec(cells[nPos].nodes[nn] * 2) = guessCenter[0];
                            distCoeffVec(cells[nPos].nodes[nn] * 2 + 1) = guessCenter[1];
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2] = guessCenter[0];
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2 + 1] = guessCenter[1];
                        }
                        else
                        {
                            distCoeffVec(cells[nPos].nodes[nn] * 2) += guessCenter[0] / 2.0;
                            distCoeffVec(cells[nPos].nodes[nn] * 2 + 1) += guessCenter[1] / 2.0;
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2] += guessCenter[0] / 2.0;
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2 + 1] += guessCenter[1] / 2.0;
                        }
                    }
                    else
                    {
                        // first or last node in line
                        if (cells[nPos].nodes[nn] % (ncellsx + 1) == 0 || cells[nPos].nodes[nn] % (ncellsx + 1) == ncellsx)
                        {
                            distCoeffVec(cells[nPos].nodes[nn] * 2) += guessCenter[0] / 2.0;
                            distCoeffVec(cells[nPos].nodes[nn] * 2 + 1) += guessCenter[1] / 2.0;
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2] += guessCenter[0] / 2.0;
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2 + 1] += guessCenter[1] / 2.0;
                        }
                        else
                        {
                            distCoeffVec(cells[nPos].nodes[nn] * 2) += guessCenter[0] / 4.0;
                            distCoeffVec(cells[nPos].nodes[nn] * 2 + 1) += guessCenter[1] / 4.0;
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2] += guessCenter[0] / 4.0;
//                            distCoeffPtr[cells[nPos].nodes[nn] * 2 + 1] += guessCenter[1] / 4.0;
                        }
                    }
                }
            }
//            ((ito::float64*)distCoeffCell.data)[0] = guessCenter[0];
//            ((ito::float64*)distCoeffCell.data)[1] = guessCenter[1];
        }
        else
        {
            retVal += normalizeInt(cells[nPos].refInt, cells[nPos].refInt);
        }
        if (useSSD)
        {
            // initial guess works on normalized patches, SSD uses raw intensities
            inFieldRef.at(ito::Range(starty, endy), ito::Range(startx, endx)).copyTo(cells[nPos].refInt);
        }
        cells[nPos].refInt = cells[nPos].refInt.reshape(2, newdim);
    }

    ito::float64 correlCoeff;

    doCalcSMatRVecFF(&inFieldRef, inFieldDef, SMat, RVec, &cells, &distCoeffVec, &correlCoeff, (ncellsx + 1) * (ncellsy + 1), flags);
/*
    ito::DataObject *tmp1 = paramsMand->at(0).getVal<ito::DataObject*>();
    ito::DataObject *tmp2 = paramsMand->at(1).getVal<ito::DataObject*>();
    *tmp1 = SMat;
    *tmp2 = RVec;
    return ito::retOk;
*/
    // ------------------------------------------------------------------------------------------
    // Gauss-Newton / Levenberg-Marquardt for the global (FE) system. SMat is the Gauss-Newton Hessian and
    // RVec the gradient of the summed criterion. LM uses Marquardt scaling SMat + mu * diag(SMat), rebuilt
    // from the undamped matrix in every iteration (fixed 2026: damping used to accumulate; the gain ratio
    // used RVec(0) instead of the gradient vector; false convergence through tiny damped steps).
    // Convergence: accepted step with max nodal displacement change < threshold (pixels).
    // ------------------------------------------------------------------------------------------
    ito::float64 mu = optimizer == 0 ? 1.0e-3 : 0.0;
    Eigen::VectorXd diagS = SMat.diagonal().cwiseMax(1e-12);
    ito::float64 correlCoeffNew;
    bool convergence = false;
    int niter = 0;
    ito::float64 damping = 2.0;
    while (!convergence && niter < maxIter)
    {
        niter++;
        Eigen::SparseMatrix<double> SMatD = SMat;
        for (int nc = 0; nc < SMatD.rows(); nc++)
            SMatD.coeffRef(nc, nc) += mu * diagS(nc);

        // the damped Gauss-Newton matrix is symmetric positive definite: sparse LDLT, SparseLU as fallback
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double> > solver;
        solver.compute(SMatD);
        bool solved = solver.info() == Eigen::Success;
        if (solved)
        {
            dCoeffVec = solver.solve(RVec * -1.0);
            solved = solver.info() == Eigen::Success;
        }
        if (!solved)
        {
            Eigen::SparseLU<Eigen::SparseMatrix<double> > solverLU;
            solverLU.compute(SMatD);
            if (solverLU.info() != Eigen::Success)
            {
                retVal += ito::RetVal(ito::retWarning, 0, tr("Sparse decomposition failed, stopping iteration").toLatin1().data());
                break;
            }
            dCoeffVec = solverLU.solve(RVec * -1.0);
        }
        distCoeffVecNew = distCoeffVec + dCoeffVec;
        const ito::float64 stepMax = dCoeffVec.cwiseAbs().maxCoeff();

        if (optimizer == 1)
        {
            // Gauss-Newton: full step
            const ito::float64 costOld = correlCoeff;
            distCoeffVec = distCoeffVecNew;
            doCalcSMatRVecFF(&inFieldRef, inFieldDef, SMat, RVec, &cells, &distCoeffVec, &correlCoeff, (ncellsx + 1) * (ncellsy + 1), flags);
            diagS = SMat.diagonal().cwiseMax(1e-12);
            // converged: small step or negligible relative decrease of the criterion with a small step (bilinear kinks)
            if (stepMax < threshold || (std::fabs(costOld - correlCoeff) <= 1.0e-8 * costOld && stepMax < 100.0 * threshold))
                convergence = true;
            continue;
        }

        // criterion for the trial step
        // criterion of the trial step, parallel over the cells (read-only access to the cells)
        correlCoeffNew = 0;
        const int ncellsTot = cells.length();
#if (USEOMP)
        #pragma omp parallel for num_threads(NTHREADS) schedule(dynamic, 2) reduction(+:correlCoeffNew)
#endif
        for (int nc = 0; nc < ncellsTot; nc++)
        {
            cell *thisCell = const_cast<cell*>(&cells.at(nc));
            ito::float64 tmpIntSqrSum, correlCoeffTmp = 0.0;
            int csy = (int)(thisCell->y1 - thisCell->y0);
            int csx = (int)(thisCell->x1 - thisCell->x0);
            ito::DataObject intInterpol(csy * csx, 3, ito::tFloat64);
            ito::DataObject intDiff(csy, csx, ito::tFloat64);
            ito::DataObject coeffsDer(csy * csx, numcoeff * 2, ito::tFloat64);

            doCalcIntDiffFF(inFieldDef, &intDiff, &intInterpol, &coeffsDer,
                thisCell, &distCoeffVecNew, flags, 2, numcoeff, &tmpIntSqrSum);
            intDiff = intDiff.mul(intDiff);
            ito::dObjHelper::meanValue(&intDiff, correlCoeffTmp, 0);
            correlCoeffNew += correlCoeffTmp * csy * csx;
        }

        // predicted decrease 0.5 * h^T (mu * D * h - g)
        const ito::float64 pred = 0.5 * dCoeffVec.dot((mu * diagS.cwiseProduct(dCoeffVec) - RVec));
        const ito::float64 ro = pred > 0 ? (correlCoeff - correlCoeffNew) / pred : -1.0;
        if (ro > 0)
        {
            const bool negligibleDecrease = (correlCoeff - correlCoeffNew) <= 1.0e-8 * correlCoeff && stepMax < 100.0 * threshold;
            distCoeffVec = distCoeffVecNew;
            doCalcSMatRVecFF(&inFieldRef, inFieldDef, SMat, RVec, &cells, &distCoeffVec, &correlCoeff, (ncellsx + 1) * (ncellsy + 1), flags);
            diagS = SMat.diagonal().cwiseMax(1e-12);
            mu *= (std::max)(1.0 / 3.0, 1.0 - std::pow(2.0 * ro - 1.0, 3.0));
            damping = 2.0;
            if (stepMax < threshold || negligibleDecrease)
                convergence = true;
        }
        else
        {
            // rejected step: converged if the undamped Gauss-Newton step is already below the threshold
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double> > solver0;
            solver0.compute(SMat);
            ito::float64 step0 = std::numeric_limits<ito::float64>::infinity();
            if (solver0.info() == Eigen::Success)
            {
                Eigen::VectorXd d0 = solver0.solve(RVec * -1.0);
                step0 = d0.cwiseAbs().maxCoeff();
                if (step0 < threshold)
                {
                    convergence = true;
                    break;
                }
            }
            mu *= damping;
            damping *= 2.0;
            if (mu > 1.0e12)
            {
                // stagnation: converged if the undamped step is small (kink of the bilinear criterion or
                // floating point resolution of the criterion), otherwise not converged
                if (step0 < 100.0 * threshold)
                    convergence = true;
                break;
            }
        }
    }
    if (statusObj)
    {
        statusObj->zeros(1, 1, ito::tInt32);
        statusObj->at<ito::int32>(0, 0) = convergence ? niter : -niter;
    }

    // clean up cached interpolation coefficients to free memory
    clearFilterCache();

    ito::DataObject distCoeffRes(distCoeff->getSize(0) / 2, 4, distCoeff->getType());
    ito::float64 *pDcr = (ito::float64*)distCoeffRes.rowPtr(0, 0);
    //ito::float64 *pScr = (ito::float64*)distCoeff->rowPtr(0, 0);
    ito::float64 *pScr = (ito::float64*)distCoeffVec.data();
    // blindly fill the node coordinates ... nodes get overwritten several times, but the strategy is simple ;-)
    for (int nc = 0; nc < cells.length(); nc++)
    {
        pDcr[cells[nc].nodes[0] * 4] = cells[nc].x0;
        pDcr[cells[nc].nodes[0] * 4 + 1] = cells[nc].y0;
        pDcr[cells[nc].nodes[0] * 4 + 2] = pScr[cells[nc].nodes[0] * 2];
        pDcr[cells[nc].nodes[0] * 4 + 3] = pScr[cells[nc].nodes[0] * 2 + 1];
        pDcr[cells[nc].nodes[1] * 4] = cells[nc].x1;
        pDcr[cells[nc].nodes[1] * 4 + 1] = cells[nc].y0;
        pDcr[cells[nc].nodes[1] * 4 + 2] = pScr[cells[nc].nodes[1] * 2];
        pDcr[cells[nc].nodes[1] * 4 + 3] = pScr[cells[nc].nodes[1] * 2 + 1];
        pDcr[cells[nc].nodes[2] * 4] = cells[nc].x0;
        pDcr[cells[nc].nodes[2] * 4 + 1] = cells[nc].y1;
        pDcr[cells[nc].nodes[2] * 4 + 2] = pScr[cells[nc].nodes[2] * 2];
        pDcr[cells[nc].nodes[2] * 4 + 3] = pScr[cells[nc].nodes[2] * 2 + 1];
        pDcr[cells[nc].nodes[3] * 4] = cells[nc].x1;
        pDcr[cells[nc].nodes[3] * 4 + 1] = cells[nc].y1;
        pDcr[cells[nc].nodes[3] * 4 + 2] = pScr[cells[nc].nodes[3] * 2];
        pDcr[cells[nc].nodes[3] * 4 + 3] = pScr[cells[nc].nodes[3] * 2 + 1];
    }
    *distCoeff = distCoeffRes;
    /*
    ito::float64 correlCoeff;
    ito::DataObject intensDiff(endy - starty, endx - startx, ito::tFloat64);
    int sizey = intensDiff.getSize(0), sizex = intensDiff.getSize(1);
    */

    return retVal;
}

//----------------------------------------------------------------------------------------------------------------------------------
