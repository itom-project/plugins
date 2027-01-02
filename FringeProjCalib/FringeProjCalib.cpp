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

#define ITOM_IMPORT_API
#define ITOM_IMPORT_PLOTAPI



#include <math.h>
#include <limits>
#include <map>
#include <vector>
#include "FringeProjCalib.h"
#include "jointCalib.h"
#include "gridDetection.h"
#include "rectifiedSearch.h"
#include "DataObject/dataobj.h"
#include "DataObject/dataObjectFuncs.h"

#include "pluginVersion.h"
#include "gitVersion.h"

#include <QtCore/QtPlugin>


#if CV_MAJOR_VERSION >= 3
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#else
#include <opencv/cv.h>
#endif

#ifdef USEOPENMP
    #define useomp 1
#else
    #define useomp 0
#endif

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalibInterface::getAddInInst(ito::AddInBase **addInInst)
{
    NEW_PLUGININSTANCE(FringeProjCalib)
    REGISTER_FILTERS_AND_WIDGETS
    return ito::retOk;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalibInterface::closeThisInst(ito::AddInBase **addInInst)
{
    REMOVE_PLUGININSTANCE(FringeProjCalib)
    return ito::retOk;
}

//----------------------------------------------------------------------------------------------------------------------------------
FringeProjCalibInterface::FringeProjCalibInterface()
{
    m_type = ito::typeAlgo;
    setObjectName("FringeProjCalib");

    m_description = QObject::tr("Algorithms used for fringe projection calibration");
    m_detaildescription = QObject::tr("This DLL contains several calibration algorithms for fringe projection.");
    m_author = PLUGIN_AUTHOR;
    m_version = PLUGIN_VERSION;
    m_minItomVer = PLUGIN_MIN_ITOM_VERSION;
    m_maxItomVer = PLUGIN_MAX_ITOM_VERSION;
    m_license = QObject::tr(PLUGIN_LICENCE);
    m_aboutThis = QObject::tr(GITVERSION);
}

//----------------------------------------------------------------------------------------------------------------------------------
FringeProjCalibInterface::~FringeProjCalibInterface()
{
    m_initParamsMand.clear();
    m_initParamsOpt.clear();
}

//----------------------------------------------------------------------------------------------------------------------------------
#if QT_VERSION < 0x050000
    Q_EXPORT_PLUGIN2(FringeProjCalibInterface, FringeProjCalibInterface)
#endif

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
FringeProjCalib::FringeProjCalib() : AddInAlgo()
{
}

//----------------------------------------------------------------------------------------------------------------------------------
FringeProjCalib::~FringeProjCalib()
{
    FilterDef *filter;
    foreach(filter, m_filterList)
    {
        delete filter;
    }
    m_filterList.clear();
}

//----------------------------------------------------------------------------------------------------------------------------------
/** initialize filter functions within this addIn
*    @param [in]    paramsMand    mandatory parameters that have to passed to the addIn on initialization
*    @param [in]    paramsOpt    optional parameters that can be passed to the addIn on initialization
*    @return                    retError in case of an error
*
*    Here are the filter functions defined that are available through this addIn.
*    These are:
*        - calcCiMap            calculate code index map (graycode)
*        - calcPhaseMapN        calculate phase map from n phase images
*        - calcPhaseMap4        calculate phase map from 4 90° shifted phase images
*        - unwrapPhaseGray    unwrap modulo 2 pi phase map using a code index map
*/
ito::RetVal FringeProjCalib::init(QVector<ito::ParamBase> * /*paramsMand*/, QVector<ito::ParamBase> * /*paramsOpt*/, ItomSharedSemaphore * /*waitCond*/)
{
    ito::RetVal retval = ito::retOk;
    FilterDef *filter = NULL;

    filter = new FilterDef(FringeProjCalib::calculateObjGrid, FringeProjCalib::calculateObjGridParams, tr("calculate object grid points"));
    m_filterList.insert("calcObjGrid", filter);

    filter = new FilterDef(FringeProjCalib::calculateObjGridV2, FringeProjCalib::calculateObjGridParams, tr("calculate object grid points"));
    m_filterList.insert("calcObjGridV2", filter);

    filter = new FilterDef(FringeProjCalib::calculateHomography, FringeProjCalib::calculateHomographyParams, tr("calculate homography"));
    m_filterList.insert("calcHomography", filter);

    filter = new FilterDef(FringeProjCalib::estimateIntExt, FringeProjCalib::estimateIntExtParams, tr("estimate internal and external camera parameters from homographies, optionally with distortion and non linear optimisation (see flags)"));
    m_filterList.insert("estimateIntExt", filter);

    filter = new FilterDef(FringeProjCalib::calibRigid, FringeProjCalib::calibRigidParams, tr("calibrate several rigidly connected cameras / projectors together, with one relative pose for all views"));
    m_filterList.insert("calibRigid", filter);

    filter = new FilterDef(FringeProjCalib::rodriguezTrans, FringeProjCalib::rodriguezTransParams, tr("rodriguez transformation for rotation vetors and matrices"));
    m_filterList.insert("rodriguezTrans", filter);

    filter = new FilterDef(FringeProjCalib::reconstruct2Cams, FringeProjCalib::reconstruct2CamsParams, reconstruct2CamsDoc);
    m_filterList.insert("reconstruct2Cams", filter);

    filter = new FilterDef(FringeProjCalib::reconstruct3Cams, FringeProjCalib::reconstruct3CamsParams, reconstruct3CamsDoc);
    m_filterList.insert("reconstruct3Cams", filter);

    setInitialized(true); //init method has been finished (independent on retval)
    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalib::close(ItomSharedSemaphore * /*waitCond*/)
{
    ito::RetVal retval = ito::retOk;

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
/** calculate object grid
*    @param [in]    paramsMand    mandatory parameters
*    @param [in]    paramsOpt    optional parameters
*
*    tries to determine the corresponding points of a regular (i.e. equidistantly spaced) grid of markers in object space
*   using the preivously detected marker points.
*/

ito::RetVal FringeProjCalib::calculateObjGridParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> * paramsOut)
{
    ito::RetVal retval = prepareParamVectors(paramsMand, paramsOpt, paramsOut);
    ito::Param param;

    if (!retval.containsError())
    {
        param = ito::Param("imageGrdPts", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("[n x 2] float64, detected grid points (u, v) from image. If it is empty, the points are detected in 'image' and returned here").toLatin1().data());
        paramsMand->append(param);
        param = ito::Param("coordSys", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("[3 x 2] float64, three points forming the coordinate system of the grid: a point on the y-axis, the origin, a point on the x-axis. If it is empty, the three markers of the target are searched in 'image' and returned here").toLatin1().data());
        paramsMand->append(param);
        param = ito::Param("objGrdPts", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("calculated object grid").toLatin1().data());
        paramsMand->append(param);

        param = ito::Param("regularGrid", ito::ParamBase::Int, 0, 1, 0, tr("not used any more, kept for compatibility").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("markerSizeX", ito::ParamBase::Double, 0.0, 100.0, 1.0, tr("distance between two markers in x-direction").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("markerSizeY", ito::ParamBase::Double, 0.0, 100.0, 1.0, tr("distance between two markers in y-direction").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("image", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("camera image of the target, only needed if imageGrdPts or coordSys is empty").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("targetType", ito::ParamBase::Int, 0, 1, 0, tr("target in the image, 0: rings or dots, darker than the background, 1: checkerboard").toLatin1().data());
        paramsOpt->append(param);
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
/** assigns the points of a planar target to its grid
*
*   Points and coordinate system can be given, or they are searched in the camera image. The numbering itself
*   (see gridDetection.h) grows from point to point and is checked with the whole grid, so that missing points, also
*   the origin, and wrong points do not matter as long as most of the grid is visible.
*   A warning is returned if the result is complete in itself, but may not be what the user expects.
*/
ito::RetVal FringeProjCalib::calculateObjGridV2(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    using namespace gridDetection;

    ito::DataObject *imgPts = (ito::DataObject*)(*paramsMand)[0].getVal<void*>();
    ito::DataObject *coordSysPts = (ito::DataObject*)(*paramsMand)[1].getVal<void*>();
    ito::DataObject *objGrdPts = (ito::DataObject*)(*paramsMand)[2].getVal<void*>();
    const ito::DataObject *image = (const ito::DataObject*)(*paramsOpt)[3].getVal<void*>();
    const bool board = (*paramsOpt)[4].getVal<int>() == 1;
    ito::RetVal retval(ito::retOk);

    if (!imgPts || !coordSysPts || !objGrdPts)
    {
        return ito::RetVal(ito::retError, 0, tr("imageGrdPts, coordSys and objGrdPts must be given").toLatin1().data());
    }

    const bool searchPts = imgPts->getDims() == 0;
    const bool searchAxes = coordSysPts->getDims() == 0;

    if (!searchPts && ((imgPts->getDims() != 2) || (imgPts->getSize(0) < 1) || (imgPts->getSize(1) != 2) || (imgPts->getType() != ito::tFloat64)))
    {
        retval += ito::RetVal(ito::retError, 0, tr("imageGrdPts must be a [n x 2] float64 data object").toLatin1().data());
    }

    if (!searchAxes && ((coordSysPts->getDims() != 2) || (coordSysPts->getSize(1) != 2) || (coordSysPts->getSize(0) != 3) || (coordSysPts->getType() != ito::tFloat64)))
    {
        retval += ito::RetVal(ito::retError, 0, tr("coordSys must be a [3 x 2] float64 data object").toLatin1().data());
    }

    if ((searchPts || searchAxes) && (!image || image->getDims() != 2))
    {
        retval += ito::RetVal(ito::retError, 0, tr("imageGrdPts or coordSys is empty, therefore a two-dimensional camera image must be given (parameter image)").toLatin1().data());
    }

    if (retval.containsError())
    {
        return retval;
    }

    std::vector<Point> detected;
    cv::Mat gray;
    if (searchPts || searchAxes)
    {
        const cv::Mat *plane = image->getCvPlaneMat(0);
        switch (image->getType())
        {
        case ito::tUInt8:
        case ito::tInt8:
        case ito::tUInt16:
        case ito::tInt16:
        case ito::tInt32:
        case ito::tFloat32:
        case ito::tFloat64:
            plane->convertTo(gray, CV_32F);
            break;
        case ito::tRGBA32:
        {
            cv::Mat tmp;
            cv::cvtColor(*plane, tmp, cv::COLOR_BGRA2GRAY);
            tmp.convertTo(gray, CV_32F);
            break;
        }
        default:
            return ito::RetVal(ito::retError, 0, tr("the type of the camera image is not supported").toLatin1().data());
        }

        if (!cv::checkRange(gray))
        {
            return ito::RetVal(ito::retError, 0, tr("the camera image contains invalid values (NaN or Inf)").toLatin1().data());
        }

        if (board)
        {
            detectCorners(gray, detected);
        }
        else
        {
            detectRings(gray, detected);
        }
    }

    std::vector<Point> points;
    if (searchPts)
    {
        points = detected;
    }
    else
    {
        for (int n = 0; n < imgPts->getSize(0); ++n)
        {
            Point p;
            p.u = imgPts->at<ito::float64>(n, 0);
            p.v = imgPts->at<ito::float64>(n, 1);
            p.outer = p.inner = 0.0;
            points.push_back(p);
        }
    }

    Grid grid;
    if (!numberGrid(points, grid))
    {
        return ito::RetVal(ito::retError, 0, tr("no regular grid found (%1 points, at least 6 points of a grid are necessary)").arg((int)points.size()).toLatin1().data());
    }

    cv::Point2d marks[3]; // point on the y-axis, origin, point on the x-axis
    if (searchAxes)
    {
        // the markers are searched in the detected points, even if other points are to be numbered
        Grid own;
        Cell origin(0, 0), ax(1, 0), ay(0, 1);
        MarkerState state = markersNone;
        if (!numberGrid(detected, own))
        {
            return ito::RetVal(ito::retError, 0, tr("no regular grid found in the camera image, coordSys is necessary").toLatin1().data());
        }
        state = board ? markersBoard(gray, own, origin, ax, ay) : markersRings(detected, own, origin, ax, ay);

        if (state == markersPartly)
        {
            retval += ito::RetVal(ito::retWarning, 0, tr("one of the three markers is hidden, origin and axes were found with the other two. Please check coordSys").toLatin1().data());
        }
        else if (state != markersFound)
        {
            axesFromImage(own, origin, ax, ay);
            retval += ito::RetVal(ito::retWarning, 0, tr("the three markers of the target were not found. The axes follow the directions of the image (x to the right, y up) and the origin is in the middle of the visible points, so it can be different in every view. Use coordSys to set them").toLatin1().data());
        }

        marks[0] = cellPosition(detected, own, Cell(origin.first + 2 * ay.first, origin.second + 2 * ay.second));
        marks[1] = cellPosition(detected, own, origin);
        marks[2] = cellPosition(detected, own, Cell(origin.first + 2 * ax.first, origin.second + 2 * ax.second));
    }
    else
    {
        for (int n = 0; n < 3; ++n)
        {
            marks[n] = cv::Point2d(coordSysPts->at<ito::float64>(n, 0), coordSysPts->at<ito::float64>(n, 1));
        }
    }

    Cell origin, ax, ay;
    if (!axesFromMarks(points, grid, marks, origin, ax, ay))
    {
        return ito::RetVal(ito::retError, 0, tr("the three points of coordSys do not fit to the grid: the second one must be at a grid point, the first and the third one on the two grid lines through it").toLatin1().data());
    }

    if (grid.cells.size() < 0.7 * points.size())
    {
        retval += ito::RetVal(ito::retWarning, 0, tr("only %1 of %2 points fit to a regular grid, please check the result").arg((int)grid.cells.size()).arg((int)points.size()).toLatin1().data());
    }

    if (grid.cells.size() < 12)
    {
        retval += ito::RetVal(ito::retWarning, 0, tr("only %1 points were found, this view should not be used for a calibration").arg((int)grid.cells.size()).toLatin1().data());
    }

    // as always, this function counts against the axes. Sorted by the position in the grid
    std::map<Cell, int> sorted;
    for (std::map<Cell, int>::const_iterator it = grid.cells.begin(); it != grid.cells.end(); ++it)
    {
        const int dx = it->first.first - origin.first, dy = it->first.second - origin.second;
        sorted[Cell(-(dx * ax.first + dy * ax.second), -(dx * ay.first + dy * ay.second))] = it->second;
    }

    cv::Mat result((int)sorted.size(), 5, CV_64F);
    int row = 0;
    for (std::map<Cell, int>::const_iterator it = sorted.begin(); it != sorted.end(); ++it, ++row)
    {
        result.at<double>(row, 0) = points[it->second].u;
        result.at<double>(row, 1) = points[it->second].v;
        result.at<double>(row, 2) = it->first.first;
        result.at<double>(row, 3) = it->first.second;
        result.at<double>(row, 4) = it->second;
    }
    const int sizes[] = { result.rows, 5 };
    *objGrdPts = ito::DataObject(2, sizes, ito::tFloat64, &result, 1);

    if (searchPts)
    {
        *imgPts = ito::DataObject((int)points.size(), 2, ito::tFloat64);
        for (int n = 0; n < (int)points.size(); ++n)
        {
            imgPts->at<ito::float64>(n, 0) = points[n].u;
            imgPts->at<ito::float64>(n, 1) = points[n].v;
        }
    }

    if (searchAxes)
    {
        *coordSysPts = ito::DataObject(3, 2, ito::tFloat64);
        for (int n = 0; n < 3; ++n)
        {
            coordSysPts->at<ito::float64>(n, 0) = marks[n].x;
            coordSysPts->at<ito::float64>(n, 1) = marks[n].y;
        }
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalib::calculateObjGrid(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    // the grid is detected by calculateObjGridV2, this function converts its result to the
    // [n x 4] format (u, v, x, y) with x and y in the units of the marker distance.
    // The x-axis points to the third and the y-axis to the first point of coordSys.
    ito::RetVal retval = calculateObjGridV2(paramsMand, paramsOpt, paramsOut);

    if (!retval.containsError())
    {
        ito::DataObject *objGrdPts = (ito::DataObject*)(*paramsMand)[2].getVal<void*>();
        const double markerSizeX = (*paramsOpt)[1].getVal<double>();
        const double markerSizeY = (*paramsOpt)[2].getVal<double>();
        const cv::Mat grid = objGrdPts->getCvPlaneMat(0)->clone();
        cv::Mat pts(grid.rows, 4, CV_64F);

        for (int n = 0; n < grid.rows; ++n)
        {
            pts.at<double>(n, 0) = grid.at<double>(n, 0);
            pts.at<double>(n, 1) = grid.at<double>(n, 1);
            pts.at<double>(n, 2) = -grid.at<double>(n, 2) * markerSizeX; // V2 counts against the axes
            pts.at<double>(n, 3) = -grid.at<double>(n, 3) * markerSizeY;
        }

        const int sizes[] = { grid.rows, 4 };
        *objGrdPts = ito::DataObject(2, sizes, ito::tFloat64, &pts, 1);
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
/** calculate homographies
*    @param [in]    paramsMand    mandatory parameters
*    @param [in]    paramsOpt    optional parameters
*
*    Calculation of the so called homographies for a set of image and object points. A homography can be regarded
*   as a simple projection matrix including camera's intrinsic and extrinsic parameters. An important issue is the
*   correct normalization of the data, see also "In Defence of the 8-point Algorithm," IEEE 1995. Or camera
*   calibration toolbox (www.vision.caltech.edu/bouguetj/calib_doc/).
*   The result maps object points (x, y, 1) to image points (u, v, 1).
*/

ito::RetVal FringeProjCalib::calculateHomographyParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> * paramsOut)
{
    ito::RetVal retval = prepareParamVectors(paramsMand, paramsOpt, paramsOut);
    ito::Param param;

    if (!retval.containsError())
    {
        param = ito::Param("gridPts", ito::ParamBase::DObjPtr, NULL, tr("detected image and corresponding object points").toLatin1().data());
        paramsMand->append(param);
        param = ito::Param("homography", ito::ParamBase::DObjPtr, NULL, tr("calculated homography").toLatin1().data());
        paramsMand->append(param);

        param = ito::Param("markerSizeX", ito::ParamBase::Double, 0.0, 100.0, 1.0, tr("not used, the object points must already contain the marker distance (calcObjGrid)").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("markerSizeY", ito::ParamBase::Double, 0.0, 100.0, 1.0, tr("not used, the object points must already contain the marker distance (calcObjGrid)").toLatin1().data());
        paramsOpt->append(param);
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalib::calculateHomography(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    ito::RetVal retval(ito::retOk);
    ito::DataObject *pts = (ito::DataObject*)(*paramsMand)[0].getVal<void*>();
    ito::int32 numPts;
    cv::Mat imgPtsNorm, objPtsNorm;
    ito::float64 SumXI = 0, SumYI = 0, SumXO = 0, SumYO = 0, RO = 0, RI = 0;
    cv::Mat ptsMat;
    ito::float64 *ptsPtr = NULL;
    ito::DataObject *Homography = (ito::DataObject*)(*paramsMand)[1].getVal<void*>();
    cv::Mat *HomographyMat;
    cv::Mat LMat, HNorm, normMatImg, normMatObj;
    cv::SVD svdRes;
    ito::float64 *LMatPtr = NULL, *imgPtsPtr = NULL, *objPtsPtr = NULL;

    if (!pts || !Homography)
    {
        return ito::RetVal(ito::retError, 0, tr("gridPts and homography must be given").toLatin1().data());
    }

    if ((pts->getDims() != 2) || (pts->getSize(1) != 4) || (pts->getType() != ito::tFloat64) || (pts->getSize(0) <= 4))
    {
        return ito::RetVal(ito::retError, 0, tr("gridPts must be a [n x 4] float64 data object with at least 5 points").toLatin1().data());
    }

    // only use valid points. The copy is continuous, this is not the case for gridPts if it is a part of another data object
    for (int npt = 0; npt < pts->getSize(0); npt++)
    {
        const cv::Mat row = pts->getCvPlaneMat(0)->row(npt);
        if (cv::checkRange(row))
        {
            ptsMat.push_back(row);
        }
    }
    if (ptsMat.rows <= 4)
    {
        return ito::RetVal(ito::retError, 0, tr("gridPts must contain at least 5 valid points").toLatin1().data());
    }
    ptsPtr = (ito::float64*)ptsMat.data;

    (*Homography) = ito::DataObject(3, 3, ito::tFloat64);
    HomographyMat = (cv::Mat*)Homography->get_mdata()[0];

    numPts = ptsMat.rows;

    for (ito::int32 npt = 0; npt < numPts; npt++)
    {
        SumXI += ptsPtr[npt * 4] / (ito::float64)numPts;
        SumYI += ptsPtr[npt * 4 + 1] / (ito::float64)numPts;
        SumXO += ptsPtr[npt * 4 + 2] / (ito::float64)numPts;
        SumYO += ptsPtr[npt * 4 + 3] / (ito::float64)numPts;
    }

    for (ito::int32 npt = 0; npt < numPts; npt++)
    {
        RO += sqrt(pow(ptsPtr[npt * 4 + 2] - SumXO, 2.0) + pow(ptsPtr[npt * 4 + 3] - SumYO, 2.0)) / (ito::float64)numPts;
        RI += sqrt(pow(ptsPtr[npt * 4] - SumXI, 2.0) + pow(ptsPtr[npt * 4 + 1] - SumYI, 2.0)) / (ito::float64)numPts;
    }
    if (!(RO > 0.0 && RI > 0.0))
    {
        return ito::RetVal(ito::retError, 0, tr("all points of gridPts are equal").toLatin1().data());
    }
    RO /= sqrt(2.0);
    RI /= sqrt(2.0);
    SumXO /= RO;
    SumYO /= RO;
    SumXI /= RI;
    SumYI /= RI;

    imgPtsNorm = cv::Mat::ones(numPts, 3, CV_64F);
    objPtsNorm = cv::Mat::ones(numPts, 3, CV_64F);
    ptsMat(cv::Rect(0, 0, 2, numPts)).copyTo(imgPtsNorm(cv::Rect(0, 0, 2, numPts)));
    ptsMat(cv::Rect(2, 0, 2, numPts)).copyTo(objPtsNorm(cv::Rect(0, 0, 2, numPts)));
//    normMatImg = (cv::Mat_<ito::float64>(3, 3) << 1.0 / RI, 0.0, -SumXI, 0.0, 1.0 / RI, SumYI, 0.0, 0.0, 1.0);
//    normMatObj = (cv::Mat_<ito::float64>(3, 3) << 1.0 / RO, 0.0, -SumXO, 0.0, 1.0 / RO, SumYO, 0.0, 0.0, 1.0);
    normMatImg = cv::Mat(cv::Matx33d(1.0 / RI, 0.0, 0.0, 0.0, 1.0 / RI, 0.0, -SumXI, -SumYI, 1.0));
    normMatObj = cv::Mat(cv::Matx33d(1.0 / RO, 0.0, 0.0, 0.0, 1.0 / RO, 0.0, -SumXO, -SumYO, 1.0));

    imgPtsNorm = imgPtsNorm * normMatImg;
    objPtsNorm = objPtsNorm * normMatObj;

    // two equations for each point, img = H * obj
    LMat = cv::Mat::zeros(2 * numPts, 9, CV_64F);
    LMatPtr = (ito::float64*)LMat.data;
    imgPtsPtr = (ito::float64*)imgPtsNorm.data;
    objPtsPtr = (ito::float64*)objPtsNorm.data;
    for (ito::int32 npt = 0; npt < numPts; npt++)
    {
        for (int coord = 0; coord < 2; coord++)
        {
            ito::float64 *row = LMatPtr + (npt * 2 + coord) * 9;
            for (int n = 0; n < 3; n++)
            {
                row[coord * 3 + n] = objPtsPtr[npt * 3 + n];
                row[6 + n] = -imgPtsPtr[npt * 3 + coord] * objPtsPtr[npt * 3 + n];
            }
        }
    }

    // the solution is the right singular vector of the smallest singular value, i.e. the last row of vt
    svdRes = cv::SVD(LMat);
    HNorm = svdRes.vt.row(8).clone().reshape(1, 3);

    // the points are row vectors, therefore the normalization matrices are transposed here
    HNorm = normMatImg.t().inv() * HNorm * normMatObj.t();
    HNorm = HNorm * (1.0 / HNorm.at<ito::float64>(2, 2));
    HNorm.copyTo(*HomographyMat);

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
/** transform rotation matrix into rotation vector or vice versa (rodriguez notation)
*    @param [in]    paramsMand    mandatory parameters
*    @param [in]    paramsOpt    optional parameters
*
*    Transform a rotation matrix into a rotation vector or vice versa following to rodriguez notation.
*/

ito::RetVal FringeProjCalib::rodriguezTransParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> * paramsOut)
{
    ito::RetVal retval = prepareParamVectors(paramsMand, paramsOpt, paramsOut);
    ito::Param param;

    if (!retval.containsError())
    {
        param = ito::Param("RIn", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("rotation matrix / vector").toLatin1().data());
        paramsMand->append(param);
        param = ito::Param("ROut", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("rotation vector / matrix").toLatin1().data());
        paramsMand->append(param);

		param = ito::Param("UseOpenCV", ito::ParamBase::In | ito::ParamBase::Int, 0, 1, 0, tr("use openCV for calculation (1) or itom implementation (0, default)").toLatin1().data());
		paramsOpt->append(param);
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalib::rodriguezTrans(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    const ito::DataObject *RIn = (*paramsMand)[0].getVal<const ito::DataObject*>();
    ito::DataObject *ROut = (*paramsMand)[1].getVal<ito::DataObject*>();

    bool opencvImpl = paramsOpt->at(0).getVal<int>() > 0 ? true : false;

    return rodriguezTrans(RIn, ROut, opencvImpl);
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalib::rodriguezTrans(const ito::DataObject *RIn, ito::DataObject *ROut, bool opencvImpl /*= false*/)
{
    //this conversion is based on http://www.mathworks.de/matlabcentral/fileexchange/41511-light-field-toolbox-v0-2/content/LFToolbox0.2/SupportFunctions/CameraCal/rodrigues.m
    ito::RetVal retval(ito::retOk);

    const ito::DataObject input = ito::dObjHelper::squeezeConvertCheck2DDataObject(RIn, "RIn", ito::Range(1,3), ito::Range(1,3), retval, -1, 2, ito::tFloat32, ito::tFloat64);
    

    if (!ROut)
    {
        retval += ito::RetVal(ito::retError, 0, tr("ROut must be given").toLatin1().data());
    }

    if (!retval.containsError())
    {
        int cvtype = (input.getType() == ito::tFloat32) ? CV_32F : CV_64F;

        // convert matrix to vector
        if (input.getSize(0) == 3 && input.getSize(1) == 3)
        {
			if (opencvImpl)
			{
				cv::Mat out;
				cv::Rodrigues(*(input.getCvPlaneMat(0)), out);
				int sizes[] = {out.rows, out.cols};
				if (out.type() == CV_32F)
				{
					*ROut = ito::DataObject(2, sizes, ito::tFloat32, &out, 1);
				}
				else if (out.type() == CV_64F)
				{
					*ROut = ito::DataObject(2, sizes, ito::tFloat64, &out, 1);
				}
				else
				{
					retval += ito::RetVal(ito::retError, 0, "invalid result from cv::Rodrigues");
				}
			}
			else
			{
				// ensure that the matrix is a pure rotation matrix. Calculated in double, also for float32 input
				cv::Mat Rin;
				input.getCvPlaneMat(0)->convertTo(Rin, CV_64F);
				cv::SVD svdRes = cv::SVD(Rin);
				cv::Mat R = svdRes.u * svdRes.vt;
				const double cosTheta = std::max(-1.0, std::min(1.0, (cv::trace(R)(0) - 1.0) / 2.0));
				cv::Mat om = cv::Mat(cv::Matx31d(R.at<double>(2,1) - R.at<double>(1,2), \
														R.at<double>(0,2) - R.at<double>(2,0), \
														R.at<double>(1,0) - R.at<double>(0,1)));
				const double sinTheta = 0.5 * cv::norm(om); // more precise than acos for small angles

				if (sinTheta > 1.0e-4)
				{
					om = om * (atan2(sinTheta, cosTheta) / (2.0 * sinTheta));
				}
				else if (cosTheta > 0)
				{
					om = om * 0.5; // small angle, theta / sin(theta) = 1
				}
				else
				{
					cv::Rodrigues(R, om); // angle near pi
				}

				cv::Mat result;
				om.convertTo(result, cvtype);
				int sizes[] = {3,1};
				*ROut = ito::DataObject(2, sizes, input.getType(), &result, 1);
			}
        }
        // convert vector to matrix
        else if ((input.getSize(0) == 1 && input.getSize(1) == 3) || (input.getSize(0) == 3 && input.getSize(1) == 1))
        {
            const cv::Mat *rod_raw = input.getCvPlaneMat(0);

			if (opencvImpl)
			{
				cv::Mat out;
				cv::Rodrigues(*(input.getCvPlaneMat(0)), out);
				int sizes[] = {out.rows, out.cols};
				if (out.type() == CV_32F)
				{
					*ROut = ito::DataObject(2, sizes, ito::tFloat32, &out, 1);
				}
				else if (out.type() == CV_64F)
				{
					*ROut = ito::DataObject(2, sizes, ito::tFloat64, &out, 1);
				}
				else
				{
					retval += ito::RetVal(ito::retError, 0, "invalid result from cv::Rodrigues");
				}
			}
			else
			{
				cv::Mat rod; // always a 3x1 vector, calculated in double, also for float32 input
				(rod_raw->cols == 3 ? cv::Mat(rod_raw->t()) : *rod_raw).convertTo(rod, CV_64F);
				double theta = cv::norm(rod);

				if (theta < std::numeric_limits<double>::epsilon())
				{
					ito::DataObject output;
					output.eye(3, input.getType());
					*ROut = output;
				}
				else
				{
					cv::Mat omega = rod / theta;
					cv::Mat A = omega * omega.t();
					cv::Mat omegav = cv::Mat(cv::Matx33d(0.0, -omega.at<double>(2), omega.at<double>(1), \
																omega.at<double>(2), 0.0, -omega.at<double>(0), \
																-omega.at<double>(1), omega.at<double>(0), 0.0));
					cv::Mat R64 = cv::Mat::eye(3, 3, CV_64F) * cos(theta) + omegav * sin(theta) + A * (1 - cos(theta));
					cv::Mat R;
					R64.convertTo(R, cvtype);

					int sizes[] = {3,3};
					*ROut = ito::DataObject(2, sizes, input.getType(), &R, 1);
				}
			}
        }
        else
        {
            retval += ito::RetVal(ito::retError, 0, tr("the input matrix must be either 3x3, 1x3 or 3x1 and of type float32 or float64").toLatin1().data());
        }
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
/** estimate internal external parameters
*    @param [in]    paramsMand    mandatory parameters
*    @param [in]    paramsOpt    optional parameters
*
*    Calculation of the so called homographies for a set of image and object points. A homography can be regarded
*   as a simple projection matrix including camera's intrinsic and extrinsic parameters. An important issue is the
*   correct normalization of the data, see also "In Defence of the 8-point Algorithm," IEEE 1995. Or camera
*   calibration toolbox (www.vision.caltech.edu/bouguetj/calib_doc/).
*/

ito::RetVal FringeProjCalib::estimateIntExtParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> * paramsOut)
{
    ito::RetVal retval = prepareParamVectors(paramsMand, paramsOpt, paramsOut);
    ito::Param param;

    if (!retval.containsError())
    {
        param = ito::Param("homographies", ito::ParamBase::DObjPtr, NULL, tr("homographies matrices").toLatin1().data());
        paramsMand->append(param);
        param = ito::Param("AMat", ito::ParamBase::DObjPtr, NULL, tr("matrix with intrinsic parameters").toLatin1().data());
        paramsMand->append(param);
        param = ito::Param("wvec", ito::ParamBase::DObjPtr, NULL, tr("rotation vector in rodrigues notation").toLatin1().data());
        paramsMand->append(param);
        param = ito::Param("tvec", ito::ParamBase::DObjPtr, NULL, tr("translation vector").toLatin1().data());
        paramsMand->append(param);

        param = ito::Param("skew", ito::ParamBase::Int, 0, 1, 0, tr("calculate with skew (closed form solution only)").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("flags", ito::ParamBase::Int, 0, 15, 0, tr("0: closed form solution without distortion (default). Sum of 1: optimise the reprojection error (needs gridPts), 2: with distortion k1, k2, p1, p2, 4: with k3, 8: with a bow of the calibration target. 2, 4 and 8 include 1.").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("gridPts", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[views x points x 4] float64, (u, v, x, y) like the result of calcObjGrid. Missing points are NaN. Only used if flags > 0").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("distCoeffs", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("[1 x 5] float64 distortion k1, k2, p1, p2, k3 as in OpenCV").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("targetBow", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("[1 x 3] float64, bow of the target z = b0*x^2 + b1*x*y + b2*y^2, x and y divided by the largest coordinate of the target").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("stdDevs", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("[1 x 9] float64, standard deviations of fx, fy, cx, cy, k1, k2, p1, p2, k3").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("circleRadius", ito::ParamBase::Double | ito::ParamBase::In, 0.0, std::numeric_limits<double>::max(), 0.0, tr("radius of the circles on the target in the units of the target coordinates, 0: no correction (default). The centre of the ellipse in the image is not the image of the circle centre. If given, the shift is calculated from the first calibration, the points are corrected and the calibration is repeated until the correction does not change any more. Use the radius of the edge that was used to detect the centres. Needs flags > 0 and points measured by a camera (not a projector)").toLatin1().data());
        paramsOpt->append(param);
        param = ito::Param("maxCenterShift", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("[1 x 1] float64, largest correction of the circle centres in pixels").toLatin1().data());
        paramsOpt->append(param);

        param = ito::Param("rms", ito::ParamBase::Double | ito::ParamBase::Out, 0.0, std::numeric_limits<double>::max(), 0.0, tr("reprojection error in pixels, 0 for the closed form solution").toLatin1().data());
        paramsOut->append(param);
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
//! convert [views x points x 4] or [devices x views x points x 4] (u, v, x, y) to the input of the joint calibration
static ito::RetVal gridPtsToProblem(const ito::DataObject *gridPts, const char *name, int dims, jointCalib::Problem &problem)
{
    if (!gridPts || gridPts->getDims() != dims || gridPts->getType() != ito::tFloat64 || gridPts->getSize(dims - 1) != 4)
    {
        return ito::RetVal::format(ito::retError, 0, "%s must be a float64 data object of size %s", name, dims == 3 ? "[views x points x 4]" : "[devices x views x points x 4]");
    }

    const int numDevices = dims == 4 ? gridPts->getSize(0) : 1;
    const int numViews = gridPts->getSize(dims - 3);
    const int numPts = gridPts->getSize(dims - 2);

    if (numViews < 3)
    {
        return ito::RetVal::format(ito::retError, 0, "%s: at least three views are necessary", name);
    }

    // The points may have a different order or be missing in some views, therefore they are
    // identified by their position on the target.
    std::map<std::pair<long, long>, int> index;
    std::vector<int> pointNo((size_t)numDevices * numViews * numPts, -1);
    std::vector<cv::Point2d> target;
    double extent = 0.0;

    for (int plane = 0; plane < numDevices * numViews; ++plane)
    {
        const cv::Mat *m = gridPts->getCvPlaneMat(plane);
        for (int n = 0; n < numPts; ++n)
        {
            const double x = std::abs(m->at<double>(n, 2)), y = std::abs(m->at<double>(n, 3));
            if (cvIsNaN(x) || cvIsInf(x) || cvIsNaN(y) || cvIsInf(y)) continue;
            extent = std::max(extent, std::max(x, y));
        }
    }
    if (extent <= 0.0)
    {
        return ito::RetVal::format(ito::retError, 0, "%s does not contain valid target coordinates", name);
    }

    for (int plane = 0; plane < numDevices * numViews; ++plane)
    {
        const cv::Mat *m = gridPts->getCvPlaneMat(plane);
        for (int n = 0; n < numPts; ++n)
        {
            const double *p = m->ptr<double>(n);
            bool valid = true;
            for (int i = 0; i < 4; ++i) valid = valid && !cvIsNaN(p[i]) && !cvIsInf(p[i]);
            if (!valid) continue;

            const std::pair<long, long> key((long)cvRound(p[2] / extent * 1.0e6), (long)cvRound(p[3] / extent * 1.0e6));
            std::map<std::pair<long, long>, int>::const_iterator it = index.find(key);
            if (it == index.end())
            {
                it = index.insert(std::make_pair(key, (int)target.size())).first;
                target.push_back(cv::Point2d(p[2], p[3]));
            }
            pointNo[(size_t)plane * numPts + n] = it->second;
        }
    }

    problem.board = cv::Mat((int)target.size(), 2, CV_64F);
    for (int n = 0; n < (int)target.size(); ++n)
    {
        problem.board.at<double>(n, 0) = target[n].x;
        problem.board.at<double>(n, 1) = target[n].y;
    }

    problem.obs.assign(numDevices, std::vector<cv::Mat>());
    for (int plane = 0; plane < numDevices * numViews; ++plane)
    {
        cv::Mat obs((int)target.size(), 2, CV_64F, cv::Scalar(std::numeric_limits<double>::quiet_NaN()));
        const cv::Mat *m = gridPts->getCvPlaneMat(plane);
        for (int n = 0; n < numPts; ++n)
        {
            const int no = pointNo[(size_t)plane * numPts + n];
            if (no < 0) continue;
            if (!cvIsNaN(obs.at<double>(no, 0)))
            {
                return ito::RetVal::format(ito::retError, 0, "%s: a target point occurs twice in the same view", name);
            }
            obs.at<double>(no, 0) = m->at<double>(n, 0);
            obs.at<double>(no, 1) = m->at<double>(n, 1);
        }
        problem.obs[plane / numViews].push_back(obs);
    }

    return ito::retOk;
}

//----------------------------------------------------------------------------------------------------------------------------------
//! write single values of the pose vectors (rotation 0..2, translation 3..5) to a [n x 3] data object
static void posesToDataObject(const std::vector<cv::Mat> &poses, int start, ito::DataObject *obj)
{
    obj->zeros((int)poses.size(), 3, ito::tFloat64);
    for (int m = 0; m < (int)poses.size(); ++m)
    {
        for (int n = 0; n < 3; ++n) obj->at<ito::float64>(m, n) = poses[m].at<double>(0, start + n);
    }
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalib::estimateIntExt(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    ito::RetVal retval(ito::retOk);
    ito::DataObject *HMats = (ito::DataObject*)(*paramsMand)[0].getVal<void*>();
    ito::DataObject *AMat = (ito::DataObject*)(*paramsMand)[1].getVal<void*>();
    ito::DataObject *wvec = (ito::DataObject*)(*paramsMand)[2].getVal<void*>();
    ito::DataObject *tvec = (ito::DataObject*)(*paramsMand)[3].getVal<void*>();
    const bool skew = (*paramsOpt)[0].getVal<int>() != 0;
    const int flags = (*paramsOpt)[1].getVal<int>();
    ito::DataObject *gridPts = (ito::DataObject*)(*paramsOpt)[2].getVal<void*>();
    ito::DataObject *distCoeffs = (ito::DataObject*)(*paramsOpt)[3].getVal<void*>();
    ito::DataObject *targetBow = (ito::DataObject*)(*paramsOpt)[4].getVal<void*>();
    ito::DataObject *stdDevs = (ito::DataObject*)(*paramsOpt)[5].getVal<void*>();
    const double circleRadius = (*paramsOpt)[6].getVal<double>();
    ito::DataObject *maxCenterShift = (ito::DataObject*)(*paramsOpt)[7].getVal<void*>();
    std::vector<double> maxShift(1, 0.0);

    if (!AMat || !wvec || !tvec)
    {
        return ito::RetVal(ito::retError, 0, tr("AMat, wvec and tvec must be given").toLatin1().data());
    }

    if (circleRadius > 0.0 && flags == 0)
    {
        return ito::RetVal(ito::retError, 0, tr("the correction of the circle centres (circleRadius) needs flags > 0").toLatin1().data());
    }

    jointCalib::Result res;
    res.rmsAll = 0.0;
    res.bow[0] = res.bow[1] = res.bow[2] = 0.0;
    cv::Mat A;

    if (flags > 0)
    {
        if (skew)
        {
            return ito::RetVal(ito::retError, 0, tr("skew is only supported by the closed form solution (flags = 0)").toLatin1().data());
        }

        jointCalib::Problem problem;
        retval += gridPtsToProblem(gridPts, "gridPts", 3, problem);
        if (retval.containsError())
        {
            return retval;
        }

        try
        {
            const char *error = jointCalib::calibrateCircles(problem, flags, circleRadius, std::vector<int>(1, 0), res, maxShift);
            if (error)
            {
                return ito::RetVal(ito::retError, 0, error);
            }
        }
        catch (cv::Exception &exc)
        {
            return ito::RetVal::format(ito::retError, 0, "%s", exc.err.c_str());
        }
        A = jointCalib::cameraMatrix(res.intr[0]);
    }
    else
    {
        // closed form solution by Zhang from the homographies object -> image
        if (!HMats || HMats->getDims() != 3 || HMats->getSize(2) != 3 || HMats->getSize(1) != 3 || HMats->getSize(0) < 3 || HMats->getType() != ito::tFloat64)
        {
            return ito::RetVal(ito::retError, 0, tr("homographies must be a [n x 3 x 3] float64 data object with n >= 3").toLatin1().data());
        }

        std::vector<cv::Mat> H;
        for (int n = 0; n < HMats->getSize(0); ++n)
        {
            H.push_back(HMats->getCvPlaneMat(HMats->seekMat(n))->clone());
        }
        if (!jointCalib::intrinsicsFromHomographies(H, skew, A))
        {
            return ito::RetVal(ito::retError, 0, tr("no valid camera matrix found, more views with clearly different tilt are needed").toLatin1().data());
        }

        res.intr.push_back(cv::Mat(cv::Mat::zeros(1, jointCalib::NK, CV_64F)));
        res.intrStd.push_back(cv::Mat(cv::Mat::zeros(1, jointCalib::NK, CV_64F)));
        for (size_t n = 0; n < H.size(); ++n)
        {
            res.pose.push_back(jointCalib::poseFromHomography(H[n], A));
        }
    }

    AMat->zeros(3, 3, ito::tFloat64);
    for (int m = 0; m < 3; ++m)
    {
        for (int n = 0; n < 3; ++n) AMat->at<ito::float64>(m, n) = A.at<double>(m, n);
    }
    posesToDataObject(res.pose, 0, wvec);
    posesToDataObject(res.pose, 3, tvec);

    if (distCoeffs)
    {
        distCoeffs->zeros(1, 5, ito::tFloat64);
        for (int n = 0; n < 5; ++n) distCoeffs->at<ito::float64>(0, n) = res.intr[0].at<double>(0, 4 + n);
    }
    if (targetBow)
    {
        targetBow->zeros(1, 3, ito::tFloat64);
        for (int n = 0; n < 3; ++n) targetBow->at<ito::float64>(0, n) = res.bow[n];
    }
    if (stdDevs)
    {
        stdDevs->zeros(1, jointCalib::NK, ito::tFloat64);
        for (int n = 0; n < jointCalib::NK; ++n) stdDevs->at<ito::float64>(0, n) = res.intrStd[0].at<double>(0, n);
    }
    if (maxCenterShift)
    {
        maxCenterShift->zeros(1, 1, ito::tFloat64);
        maxCenterShift->at<ito::float64>(0, 0) = maxShift[0];
    }
    (*paramsOut)[0].setVal<double>(res.rmsAll);

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
//----------------------------------------------------------------------------------------------------------------------------------
/** calibrate several rigidly connected devices together
*    @param [in]    paramsMand    mandatory parameters
*    @param [in]    paramsOpt    optional parameters
*
*    All cameras and projectors of a rigid setup are optimised together. The relative pose between the devices
*   is the same for all views, only the position of the calibration target changes.
*/
ito::RetVal FringeProjCalib::calibRigidParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> * paramsOut)
{
    ito::RetVal retval = prepareParamVectors(paramsMand, paramsOpt, paramsOut);

    if (!retval.containsError())
    {
        const int out = ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out;
        paramsMand->append(ito::Param("gridPts", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[devices x views x points x 4] float64, (u, v, x, y) like the result of calcObjGrid. View n of every device must show the target in the same position. Missing points are NaN. For a projector, (u, v) are the projector pixels obtained from the phase maps").toLatin1().data()));
        paramsMand->append(ito::Param("AMats", out, NULL, tr("[devices x 3 x 3] float64 camera matrices").toLatin1().data()));
        paramsMand->append(ito::Param("distCoeffs", out, NULL, tr("[devices x 5] float64 distortion k1, k2, p1, p2, k3 as in OpenCV").toLatin1().data()));
        paramsMand->append(ito::Param("rvecsRel", out, NULL, tr("[devices x 3] float64 rotation vectors from the first device to each device").toLatin1().data()));
        paramsMand->append(ito::Param("tvecsRel", out, NULL, tr("[devices x 3] float64 translations from the first device to each device").toLatin1().data()));
        paramsMand->append(ito::Param("rvecs", out, NULL, tr("[views x 3] float64 rotation vectors from the target to the first device").toLatin1().data()));
        paramsMand->append(ito::Param("tvecs", out, NULL, tr("[views x 3] float64 translations from the target to the first device").toLatin1().data()));

        paramsOpt->append(ito::Param("flags", ito::ParamBase::Int, 0, 63, 7, tr("sum of 2: with distortion k1, k2, p1, p2, 4: with k3, 8: with a bow of the calibration target, 16: with a free-form correction of the projector, see freeForm, 32: also estimate the positions of the target points, see targetPoints (default 7). The reprojection error is always optimised").toLatin1().data()));
        paramsOpt->append(ito::Param("targetBow", out, NULL, tr("[1 x 3] float64, bow of the target z = b0*x^2 + b1*x*y + b2*y^2, x and y divided by the largest coordinate of the target").toLatin1().data()));
        paramsOpt->append(ito::Param("stdDevs", out, NULL, tr("[devices x 9] float64, standard deviations of fx, fy, cx, cy, k1, k2, p1, p2, k3").toLatin1().data()));
        paramsOpt->append(ito::Param("rmsDevices", out, NULL, tr("[1 x devices] float64, reprojection error of each device in pixels").toLatin1().data()));
        paramsOpt->append(ito::Param("circleRadius", ito::ParamBase::Double | ito::ParamBase::In, 0.0, std::numeric_limits<double>::max(), 0.0, tr("radius of the circles on the target in the units of the target coordinates, 0: no correction (default). The centre of the ellipse in the image is not the image of the circle centre. If given, the shift is calculated from the first calibration, the points are corrected and the calibration is repeated until the correction does not change any more. Use the radius of the edge that was used to detect the centres").toLatin1().data()));
        paramsOpt->append(ito::Param("projectorSources", ito::ParamBase::IntArray | ito::ParamBase::In, NULL, tr("only needed if circleRadius > 0: one value per device. 0: the device is a camera. For a projector: the cameras whose detected circle centres were used to read the projector coordinates from the phase maps, sum of 1 (first device), 2 (second device), 4... If the coordinates were averaged over several cameras, add their values. Example for camera, camera, projector with averaged coordinates: [0, 0, 3]").toLatin1().data()));
        paramsOpt->append(ito::Param("maxCenterShift", out, NULL, tr("[1 x devices] float64, largest correction of the circle centres of each device in pixels").toLatin1().data()));
        paramsOpt->append(ito::Param("freeForm", out, NULL, tr("[1 x 22] float64, free-form correction of the projector, needed if flags contains 16. It describes smooth deviations that the distortion coefficients cannot describe (polynomial of order 3 and 4). Pass it to freeFormProjector of reconstruct3Cams or freeForm2 of reconstruct2Cams, otherwise the result is wrong. The projector is the device with a value > 0 in projectorSources, else the last device. Use at least 15 views that cover the whole measurement area, otherwise a warning is returned").toLatin1().data()));
        paramsOpt->append(ito::Param("targetPoints", out, NULL, tr("[points x 5] float64, nominal position x, y and estimated position x, y, z of every target point, only if flags contains 32 (full bundle adjustment). Useful if the target is not exact, e.g. printed on paper. An exact target gives better results without it. Use at least 9 views with clearly different tilt, otherwise a warning is returned. Scale and position of the target are kept on average").toLatin1().data()));
        paramsOpt->append(ito::Param("targetTolerance", ito::ParamBase::Double | ito::ParamBase::In, 0.0, std::numeric_limits<double>::max(), 0.0, tr("only used if flags contains 32: expected error (standard deviation) of the target points in the units of the target coordinates. 0: 1/200 of the distance between two points (default), e.g. 0.1 mm for 20 mm").toLatin1().data()));

        paramsOut->append(ito::Param("rms", ito::ParamBase::Double | ito::ParamBase::Out, 0.0, std::numeric_limits<double>::max(), 0.0, tr("reprojection error of all devices in pixels").toLatin1().data()));
    }

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
ito::RetVal FringeProjCalib::calibRigid(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    ito::DataObject *out[6];
    for (int n = 0; n < 6; ++n)
    {
        out[n] = (ito::DataObject*)(*paramsMand)[n + 1].getVal<void*>();
        if (!out[n])
        {
            return ito::RetVal(ito::retError, 0, tr("all mandatory output objects must be given").toLatin1().data());
        }
    }
    const int flags = (*paramsOpt)[0].getVal<int>();
    ito::DataObject *targetBow = (ito::DataObject*)(*paramsOpt)[1].getVal<void*>();
    ito::DataObject *stdDevs = (ito::DataObject*)(*paramsOpt)[2].getVal<void*>();
    ito::DataObject *rmsDevices = (ito::DataObject*)(*paramsOpt)[3].getVal<void*>();
    const double circleRadius = (*paramsOpt)[4].getVal<double>();
    const int *src = (*paramsOpt)[5].getVal<int*>();
    std::vector<int> sources;
    if (src)
    {
        sources.assign(src, src + (*paramsOpt)[5].getLen());
    }
    ito::DataObject *maxCenterShift = (ito::DataObject*)(*paramsOpt)[6].getVal<void*>();
    std::vector<double> maxShift;

    jointCalib::Problem problem;
    ito::RetVal retval = gridPtsToProblem((ito::DataObject*)(*paramsMand)[0].getVal<void*>(), "gridPts", 4, problem);
    if (retval.containsError())
    {
        return retval;
    }
    if (circleRadius > 0.0 && sources.size() != problem.obs.size())
    {
        return ito::RetVal(ito::retError, 0, tr("projectorSources must have one value per device if circleRadius is given").toLatin1().data());
    }

    ito::DataObject *freeForm = (ito::DataObject*)(*paramsOpt)[7].getVal<void*>();
    if (flags & jointCalib::flagFreeForm)
    {
        if (!freeForm)
        {
            return ito::RetVal(ito::retError, 0, tr("freeForm must be given if flags contains 16, since the reconstruction needs it").toLatin1().data());
        }
        int projectors = 0;
        for (size_t d = 0; d < sources.size(); ++d)
        {
            if (sources[d] > 0)
            {
                problem.freeFormDevice = (int)d;
                ++projectors;
            }
        }
        if (projectors > 1)
        {
            return ito::RetVal(ito::retError, 0, tr("the free-form correction is only possible for one projector").toLatin1().data());
        }
    }

    ito::DataObject *targetPoints = (ito::DataObject*)(*paramsOpt)[8].getVal<void*>();
    problem.targetTolerance = (*paramsOpt)[9].getVal<double>();

    jointCalib::Result res;
    try
    {
        const char *error = jointCalib::calibrateCircles(problem, flags, circleRadius, sources, res, maxShift);
        if (error)
        {
            return ito::RetVal(ito::retError, 0, error);
        }
    }
    catch (cv::Exception &exc)
    {
        return ito::RetVal::format(ito::retError, 0, "%s", exc.err.c_str());
    }

    const int numDevices = (int)res.intr.size();
    std::vector<cv::Mat> A;
    out[1]->zeros(numDevices, 5, ito::tFloat64);
    for (int d = 0; d < numDevices; ++d)
    {
        A.push_back(jointCalib::cameraMatrix(res.intr[d]));
        for (int n = 0; n < 5; ++n) out[1]->at<ito::float64>(d, n) = res.intr[d].at<double>(0, 4 + n);
    }
    const int sizes[] = { numDevices, 3, 3 };
    *out[0] = ito::DataObject(3, sizes, ito::tFloat64, &A[0], numDevices);
    posesToDataObject(res.rel, 0, out[2]);
    posesToDataObject(res.rel, 3, out[3]);
    posesToDataObject(res.pose, 0, out[4]);
    posesToDataObject(res.pose, 3, out[5]);

    if (targetBow)
    {
        targetBow->zeros(1, 3, ito::tFloat64);
        for (int n = 0; n < 3; ++n) targetBow->at<ito::float64>(0, n) = res.bow[n];
    }
    if (stdDevs)
    {
        stdDevs->zeros(numDevices, jointCalib::NK, ito::tFloat64);
        for (int d = 0; d < numDevices; ++d)
        {
            for (int n = 0; n < jointCalib::NK; ++n) stdDevs->at<ito::float64>(d, n) = res.intrStd[d].at<double>(0, n);
        }
    }
    if (rmsDevices)
    {
        rmsDevices->zeros(1, numDevices, ito::tFloat64);
        for (int d = 0; d < numDevices; ++d) rmsDevices->at<ito::float64>(0, d) = res.rms[d];
    }
    if (maxCenterShift)
    {
        maxCenterShift->zeros(1, numDevices, ito::tFloat64);
        for (int d = 0; d < numDevices; ++d) maxCenterShift->at<ito::float64>(0, d) = maxShift[d];
    }
    if (flags & jointCalib::flagFreeForm)
    {
        freeForm->zeros(1, jointCalib::FreeForm::N, ito::tFloat64);
        for (int n = 0; n < jointCalib::FreeForm::N; ++n) freeForm->at<ito::float64>(0, n) = res.freeForm.at<double>(0, n);
        const int minViews = 15;
        if ((int)res.pose.size() < minViews)
        {
            retval += ito::RetVal::format(ito::retWarning, 0, tr("only %i views for the free-form correction, at least %i are recommended. Please check the result with a flat plate").toLatin1().data(), (int)res.pose.size(), minViews);
        }
    }
    if (flags & jointCalib::flagTargetPoints)
    {
        if (targetPoints)
        {
            targetPoints->zeros(res.target.rows, 5, ito::tFloat64);
            for (int i = 0; i < res.target.rows; ++i)
            {
                for (int n = 0; n < 2; ++n) targetPoints->at<ito::float64>(i, n) = problem.board.at<double>(i, n);
                for (int n = 0; n < 3; ++n) targetPoints->at<ito::float64>(i, 2 + n) = res.target.at<double>(i, n);
            }
        }
        const int minViews = 9;
        if ((int)res.pose.size() < minViews)
        {
            retval += ito::RetVal::format(ito::retWarning, 0, tr("only %i views to estimate the target points, at least %i are recommended. This only helps if the target is not exact, e.g. a printed one").toLatin1().data(), (int)res.pose.size(), minViews);
        }
    }
    (*paramsOut)[0].setVal<double>(res.rmsAll);

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
//! apply the free-form correction of calibRigid to an undistorted phase map (float64), nothing is done if freeForm is not given
static ito::RetVal applyFreeForm(const ito::DataObject *freeForm, const char *name, ito::DataObject &phaseMap)
{
    ito::RetVal retval;
    if (!freeForm || freeForm->getDims() == 0)
    {
        return retval;
    }
    const int n = jointCalib::FreeForm::N;
    const ito::DataObject f = ito::dObjHelper::squeezeConvertCheck2DDataObject(freeForm, name, ito::Range(1, 1), ito::Range(n, n), retval, ito::tFloat64, 1, ito::tFloat64);
    if (!retval.containsError())
    {
        const cv::Mat coeffs = *(f.getCvPlaneMat(0));
        if (!cv::checkRange(coeffs) || coeffs.at<double>(0, 2) <= 0.0 || coeffs.at<double>(0, 3) <= 0.0)
        {
            return ito::RetVal::format(ito::retError, 0, QObject::tr("%s is not a valid result of calibRigid").toLatin1().data(), name);
        }
        const cv::Mat corrected = jointCalib::FreeForm::correctMap(*(phaseMap.getCvPlaneMat(0)), coeffs);
        phaseMap = ito::DataObject(corrected.rows, corrected.cols, ito::tFloat64); // the input must not be changed
        corrected.copyTo(*(phaseMap.getCvPlaneMat(0)));
    }
    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
const QString FringeProjCalib::reconstruct2CamsDoc = QObject::tr("reconstructs a depth or 3D image from two undistorted phase maps, obtained by \n\
any triangulation method. The phase images can be obtained via fringe projection or a stereo image setup using any triangulation angle. \n\
\n\
You need a calibrated setup with the intrinsic parameters (cameraMatrix) and the extrinsic parameters (Rodrigues rvec and translation tvec) obtained \n\
e.g. via cvCalibrateCamera. The output will be the reconstructed 2.5D depth map or a three dimensional matrix with (x,y,z) tuples for each point. \n\
Additionally, you can obtain the corresponding color values for each 3D point if you pass the undistorted color image of the first camera. \n\
\n\
The algorithm is a search algorithm where you give the corner coordinates of a three volume (given in world coordinates) and a certain step size. \n\
For each possible point in this volume, the rays to both cameras are calculated and the corresponding phase values are compared. If both phase values \n\
are pretty similar, the volume point is considered to be part of the reconstructed surface. In order to speed up the search, the volume is scanned in \n\
z-direction using a bisection method. At first, the volume is sampled in z within nrOfSteps[2] steps and the position of the minimum phase difference \n\
is considered to be starting point for an iterative search (up to nrOfIntervalSplits iteration). In each iteration, the search window in z-direction \n\
is twice the step size of the search one iteration before and centered around the temporary best position. Therefore choose nrOfIntervalSplits and \n\
nrOfSteps carefully to guarantee a fast but accurate convergence (e.g. nrOfSteps[2] = 10 and nrOfIntervalSplits=6. \n\
\n\
The two devices can be a camera and the projector, or two cameras that see the same projected fringes. With two cameras, errors of the \n\
projected phase have the same effect on both phase maps and cancel out. Use calibRigid to get the poses of the two cameras. \n\
\n\
With method = 1, both phase maps are rectified first, such that corresponding points are in the same row. All positions with the same phase are \n\
determined in this row. Points with more than one possible position are not returned. The first device should be a camera.");

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ ito::RetVal FringeProjCalib::reconstruct2CamsParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> *paramsOut)
{
    ito::Param param;
    ito::RetVal retval = ito::retOk;
    retval += prepareParamVectors(paramsMand,paramsOpt,paramsOut);
    if (retval.containsError()) return retval;

    paramsMand->append(ito::Param("cameraMatrix1", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[3 x 3] 32 or 64 bit floating point camera matrix for the first camera").toLatin1().data()));
    paramsMand->append(ito::Param("cameraMatrix2", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[3 x 3] 32 or 64 bit floating point camera matrix for the second camera").toLatin1().data()));
    paramsMand->append(ito::Param("rvec1", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[3 x 1] 32 or 64 bit floating point matrix with rodriguez rotation values for the first camera vs. world").toLatin1().data()));
    paramsMand->append(ito::Param("rvec2", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[3 x 1] 32 or 64 bit floating point matrix with rodriguez rotation values for the second camera vs. world").toLatin1().data()));
    paramsMand->append(ito::Param("tvec1", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[3 x 1] 32 or 64 bit floating point matrix with transformation vector for the first camera vs. world").toLatin1().data()));
    paramsMand->append(ito::Param("tvec2", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[3 x 1] 32 or 64 bit floating point matrix with transformation vector for the second camera vs. world").toLatin1().data()));
    paramsMand->append(ito::Param("undistortedPhaseMap1", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("32 or 64 bit floating point phase map (undistorted) of first camera").toLatin1().data()));
    paramsMand->append(ito::Param("undistortedPhaseMap2", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("32 or 64 bit floating point phase map (undistorted) of second camera").toLatin1().data()));
    paramsMand->append(ito::Param("output", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("resulting matrix").toLatin1().data()));

    paramsMand->append(ito::Param("worldOrigin1", ito::ParamBase::DoubleArray | ito::ParamBase::In, NULL, tr("(x0, y0, z0) in world coordinate as starting point for the search algorithm").toLatin1().data()));
    paramsMand->append(ito::Param("worldOrigin2", ito::ParamBase::DoubleArray | ito::ParamBase::In, NULL, tr("(x1, y1, z1) in world coordinate as end point for the search algorithm").toLatin1().data()));
    paramsMand->append(ito::Param("nrOfSteps", ito::ParamBase::IntArray | ito::ParamBase::In, NULL, tr("(numPointsX, numPointsY, numPointsZ) for the search algorithm").toLatin1().data()));
    paramsMand->append(ito::Param("nrOfIntervalSplits", ito::ParamBase::Int | ito::ParamBase::In, 1, 1000, 4, tr("number of interval splits concerning the Newton bisection method").toLatin1().data()));

    paramsOpt->append(ito::Param("outputFormat", ito::ParamBase::Int | ito::ParamBase::In, 0, new ito::IntMeta(0, 1), tr("0: regular [m x n] grid matrix with z-values, 1: [3 x m x n] point matrix with (x,y,z)").toLatin1().data()));
    paramsOpt->append(ito::Param("phaseDifferences", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("[m x n] float64 matrix with determined phase differences for each sampled point").toLatin1().data()));
    paramsOpt->append(ito::Param("maxPhaseDifference", ito::ParamBase::Double | ito::ParamBase::In, 0.0, std::numeric_limits<double>::max(), 2.0, tr("maximum phase difference").toLatin1().data()));

    paramsOpt->append(ito::Param("undistortedColorImage1", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("RGBA32 image (undistorted) of first camera").toLatin1().data()));
    paramsOpt->append(ito::Param("outputColor", ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out, NULL, tr("if undistortedColorImage1 is given, this dataObject may contain a grid matrix with the color value of the object").toLatin1().data()));
    paramsOpt->append(ito::Param("maxInterpolationDifference", ito::ParamBase::Double | ito::ParamBase::In, -1.0, std::numeric_limits<double>::max(), -1.0, tr("no interpolation between neighboured pixels of a phase map if their phase differs by more than this value (phase jump), -1: use maxPhaseDifference").toLatin1().data()));
    paramsOpt->append(ito::Param("method", ito::ParamBase::Int | ito::ParamBase::In, 0, 1, 0, tr("0: search in the volume along z, 1: search in rectified phase maps (faster, ambiguous points are removed. nrOfSteps[2] and nrOfIntervalSplits are not used)").toLatin1().data()));
    paramsOpt->append(ito::Param("freeForm2", ito::ParamBase::DObjPtr | ito::ParamBase::In, NULL, tr("[1 x 22] float64, free-form correction from calibRigid, if the second device is the projector and was calibrated with it").toLatin1().data()));

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ ito::RetVal FringeProjCalib::reconstruct2Cams(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> *paramsOut)
{
    ito::RetVal retval = ito::retOk;

    //check incoming parameters
    int sizeLimits3x3[] = {3, 3, 3, 3};
    int sizeLimits3x1[] = {3, 3, 1, 1};
    int sizeLimits[] = {1, 1, std::numeric_limits<int>::max(), std::numeric_limits<int>::max()};
    const ito::DataObject cameraMatrix1 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(0).getVal<const ito::DataObject*>(), "cameraMatrix1", ito::Range(3,3), ito::Range(3,3), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
    const ito::DataObject rvec1 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(2).getVal<const ito::DataObject*>(), "rvec1", ito::Range(1,3), ito::Range(1,3), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
    const ito::DataObject tvec1 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(4).getVal<const ito::DataObject*>(), "tvec1", ito::Range(1,3), ito::Range(1,3), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
    
    const ito::DataObject cameraMatrix2 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(1).getVal<const ito::DataObject*>(), "cameraMatrix2", ito::Range(3,3), ito::Range(3,3), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
    const ito::DataObject rvec2 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(3).getVal<const ito::DataObject*>(), "rvec2", ito::Range(1,3), ito::Range(1,3), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
    const ito::DataObject tvec2 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(5).getVal<const ito::DataObject*>(), "tvec2", ito::Range(1,3), ito::Range(1,3), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
    
    const ito::DataObject phasemap1 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(6).getVal<const ito::DataObject*>(), "undistortedPhaseMap1", ito::Range(1,std::numeric_limits<int>::max()), ito::Range(1,std::numeric_limits<int>::max()), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
    ito::DataObject phasemap2 = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(7).getVal<const ito::DataObject*>(), "undistortedPhaseMap2", ito::Range(1,std::numeric_limits<int>::max()), ito::Range(1,std::numeric_limits<int>::max()), retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);

    ito::DataObject *phaseDifferences = paramsOpt->at(1).getVal<ito::DataObject*>();
    const ito::DataObject *undistortedColorImage1 = paramsOpt->at(3).getVal<const ito::DataObject*>();
    ito::DataObject undistColorImage1;
    ito::DataObject *outputColor = paramsOpt->at(4).getVal<ito::DataObject*>();

    // calibRigid returns the vectors as rows, therefore [1 x 3] is possible, too
    if (!retval.containsError() && (rvec1.getTotal() != 3 || rvec2.getTotal() != 3 || tvec1.getTotal() != 3 || tvec2.getTotal() != 3))
    {
        retval += ito::RetVal(ito::retError, 0, tr("rvec1, rvec2, tvec1 and tvec2 must have three values").toLatin1().data());
    }

    if (!undistortedColorImage1)
    {
        if (outputColor)
        {
            retval += ito::RetVal(ito::retWarning, 0, tr("no output color image will be generated since undistortedColorImage1 is missing").toLatin1().data());
        }
        outputColor = NULL;
    }
    else
    {
        const ito::Range rowSize(phasemap1.getSize(0), phasemap1.getSize(0));
        const ito::Range colSize(phasemap1.getSize(1), phasemap1.getSize(1));
        undistColorImage1 = ito::dObjHelper::squeezeConvertCheck2DDataObject(undistortedColorImage1, "undistortedColorImage1", rowSize, colSize, retval, ito::tRGBA32, 1, ito::tRGBA32);
    }

    double maxPhaseDifference = paramsOpt->at(2).getVal<double>();
    double maxInterpolationDifference = paramsOpt->at(5).getVal<double>();
    if (maxInterpolationDifference < 0.0)
    {
        maxInterpolationDifference = maxPhaseDifference;
    }
    
    ito::DataObject *output = paramsMand->at(8).getVal<ito::DataObject*>();
    if (!output)
    {
        retval += ito::RetVal(ito::retError, 0, tr("output must be given").toLatin1().data());
    }
    if (!retval.containsError() && (phasemap1.getSize(0) < 2 || phasemap1.getSize(1) < 2 || phasemap2.getSize(0) < 2 || phasemap2.getSize(1) < 2))
    {
        retval += ito::RetVal(ito::retError, 0, tr("the phase maps must have at least 2 x 2 pixels").toLatin1().data());
    }
    if (!retval.containsError())
    {
        retval += applyFreeForm(paramsOpt->at(7).getVal<const ito::DataObject*>(), "freeForm2", phasemap2);
    }
    const int method = paramsOpt->at(6).getVal<int>();

    double *xyz0 = paramsMand->at(9).getVal<double*>();
    int xyz0_len = paramsMand->at(9).getLen();

    double *xyz1 = paramsMand->at(10).getVal<double*>();
    int xyz1_len = paramsMand->at(10).getLen();

    int *xyzSteps = paramsMand->at(11).getVal<int*>();
    int xyzSteps_len = paramsMand->at(11).getLen();

    int nrOfIntervalSplits = paramsMand->at(12).getVal<int>();

    int outputFormat = paramsOpt->at(0).getVal<int>();

    if (!retval.containsError())
    {
        if (xyz0_len != 3)
        {
            retval += ito::RetVal(ito::retError, 0, tr("worldOrigin1 must have three values").toLatin1().data());
        }
        if (xyz1_len != 3)
        {
            retval += ito::RetVal(ito::retError, 0, tr("worldOrigin2 must have three values").toLatin1().data());
        }
        if (xyzSteps_len != 3)
        {
            retval += ito::RetVal(ito::retError, 0, tr("nrOfSteps must have three values").toLatin1().data());
        }
        else if (xyzSteps[0] < 2 || xyzSteps[1] < 2 || xyzSteps[2] < 2)
        {
            retval += ito::RetVal(ito::retError, 0, tr("nrOfSteps must always be >= 2").toLatin1().data());
        }
        else if (xyzSteps[2] < 4 && nrOfIntervalSplits > 1 && method == 0)
        {
            retval += ito::RetVal(ito::retWarning, 0, tr("the search interval does not get smaller if nrOfSteps[2] is < 4").toLatin1().data());
        }
    }

    if (!retval.containsError())
    {
        cv::Mat phaseDifferences_;
        ito::float64 *phaseDifferencesPtr = NULL;
        if (phaseDifferences)
        {
            phaseDifferences_.create(xyzSteps[1], xyzSteps[0], CV_64FC1);
            phaseDifferencesPtr = (ito::float64*)phaseDifferences_.ptr(0);
        }

        cv::Mat surface(xyzSteps[1], xyzSteps[0], CV_64FC1);
        ito::float64 *surfacePtr = (ito::float64*)surface.ptr(0);
        cv::Mat surfaceY, surfaceZ;
        ito::float64 *surfacePtrY = NULL;
        ito::float64 *surfacePtrZ = NULL;

        if (outputFormat) //3d point cloud
        {
            surfaceY.create(xyzSteps[1], xyzSteps[0], CV_64FC1);
            surfaceZ.create(xyzSteps[1], xyzSteps[0], CV_64FC1);
            surfacePtrY = (ito::float64*)surfaceY.ptr(0);
            surfacePtrZ = (ito::float64*)surfaceZ.ptr(0);
        }

        cv::Mat outputColor_;
        ito::Rgba32 *outputColorPtr = NULL;
        if (outputColor)
        {
            outputColor_.create(xyzSteps[1], xyzSteps[0], CV_8UC4);
            outputColorPtr = (ito::Rgba32*)outputColor_.ptr(0);
        }

        cv::Mat R1, R2, T1, T2;
        cv::Mat PMat1, PMat2;
        int minM[2], maxM[2], minN[2], maxN[2];
        const cv::Mat *phamap1 = phasemap1.getCvPlaneMat(0);
        const cv::Mat *phamap2 = phasemap2.getCvPlaneMat(0);
        const cv::Mat *colormap = undistortedColorImage1 ? undistColorImage1.getCvPlaneMat(0) : NULL;

        //determine 4x3 matrix PMat = A[R|t] (A is cameraMatrix)

        //determine R [3x3] from rvec (Rodrigues)
        cv::Rodrigues(*(rvec1.getCvPlaneMat(0)), R1);
        cv::Rodrigues(*(rvec2.getCvPlaneMat(0)), R2);

        T1 = cv::Mat(3,4,CV_64FC1);
        T2 = cv::Mat(3,4,CV_64FC1);

        cv::Mat tempMat = T1.colRange(0,3);
        R1.copyTo(tempMat);
        tempMat = T1.col(3);
        const cv::Mat t1Vec = tvec1.getCvPlaneMat(0)->clone().reshape(1, 3);
        t1Vec.copyTo(tempMat);

        tempMat = T2.colRange(0,3);
        R2.copyTo(tempMat);
        tempMat = T2.col(3);
        const cv::Mat t2Vec = tvec2.getCvPlaneMat(0)->clone().reshape(1, 3);
        t2Vec.copyTo(tempMat);

        PMat1 = *(cameraMatrix1.getCvPlaneMat(0)) * T1;
        PMat2 = *(cameraMatrix2.getCvPlaneMat(0)) * T2;

        minN[0] = 0;
        minM[0] = 0;
        maxN[0] = phamap1->cols - 1;
        maxM[0] = phamap1->rows - 1;

        minN[1] = 0;
        minM[1] = 0;
        maxN[1] = phamap2->cols - 1;
        maxM[1] = phamap2->rows - 1;

        double dxdydz[] = { 0.0, 0.0, 0.0 };
        for (int i = 0; i < 3; ++i) dxdydz[i] = (xyz1[i] - xyz0[i]) / (xyzSteps[i] - 1);

        const double measSizeX = xyzSteps[0] * dxdydz[0]; 
        const double measSizeY = xyzSteps[1] * dxdydz[1];
        const double intervalSplit = nrOfIntervalSplits;
        const int intervalSteps = xyzSteps[2];
        const double gridSizeX = measSizeX / xyzSteps[0];
        const double gridSizeY = measSizeY / xyzSteps[1];
        
        rectifiedSearch::Volume volume;
        for (int i = 0; i < 3; ++i)
        {
            volume.origin[i] = xyz0[i];
            volume.inc[i] = dxdydz[i];
            volume.steps[i] = xyzSteps[i];
        }
        rectifiedSearch::Grid grid(volume);
        if (method == 1)
        {
            const rectifiedSearch::Device dev1 = { cv::Matx33d(*(cameraMatrix1.getCvPlaneMat(0))), cv::Matx33d(R1), cv::Vec3d(t1Vec), phamap1 };
            const rectifiedSearch::Device dev2 = { cv::Matx33d(*(cameraMatrix2.getCvPlaneMat(0))), cv::Matx33d(R2), cv::Vec3d(t2Vec), phamap2 };
            const rectifiedSearch::Settings settings = { maxInterpolationDifference, maxPhaseDifference, 0.0, true };
            const char *error = rectifiedSearch::reconstruct(dev1, dev2, NULL, volume, settings, grid);
            if (error)
            {
                return retval + ito::RetVal(ito::retError, 0, error);
            }
        }

#if (useomp)
#pragma omp parallel num_threads(ito::AddInBase::getMaximumThreadCount())
        {
#endif
        //variables separated for each thread
        double intervalInc;
        int q;
        double zInit;
        int r;

        //ptCam1_final = pMat1_ * ptWorld
        /* this is equal to
            ptWorld[2] = 0; (denoted z in the following)
            ptCam1 = pMat1_ * ptWorld
            ptCam1_final = ptCam1 +  vec(pMat1_(0,2)*z, pMat1_(1,2)*z, pMat1_(2,2)*z); (z varying
        */
        cv::Vec3d ptCam1, ptCam2; //pre-cached version
        cv::Vec3d ptCam1_final, ptCam2_final;
        cv::Vec4d ptWorld;
        ptWorld[2] = 0.0;
        ptWorld[3] = 1.0;
        cv::Matx34d pMat1_(PMat1);
        cv::Matx34d pMat2_(PMat2);

        double minPhaseDiff;
        int minPhaseDiffIdx;
        double zBestPos = 0.0;
        double tempPhaseDiff;

        double phaseCam1, phaseCam2;
        double zVal;
        double scaling;
        
#if (useomp)
        #pragma omp for schedule(guided)
#endif
        //loop over all columns (x-direction)
        for (int n = 0; n < xyzSteps[0]; ++n)
        {
            ptWorld[0] = n * gridSizeX + xyz0[0];

            //loop over all rows (y-direction)
            for (int m = 0; m < xyzSteps[1]; ++m)
            {
                ptWorld[1] = m * gridSizeY + xyz0[1];
                //ptWorld[2] = 0.0;
                //ptWorld[3] = 1.0;
                ptCam1 = pMat1_ * ptWorld;
                ptCam2 = pMat2_ * ptWorld;

                intervalInc = dxdydz[2];
                zInit = xyz0[2];

                minPhaseDiff = std::numeric_limits<double>::infinity();
                minPhaseDiffIdx = 0;

                if (method == 1)
                {
                    zBestPos = grid.z.at<double>(m, n);
                    if (rectifiedSearch::valid(zBestPos))
                    {
                        minPhaseDiff = 0.0;
                    }
                }

                for (int p = 0; p < intervalSplit && method == 0; ++p)
                {
                    q = 0;

                    while ((q < intervalSteps) && (minPhaseDiff > 0.001))
                    {
                        zVal = zInit + q * intervalInc;

                        //check camera 1
                        scaling = (ptCam1[2] + pMat1_(2,2)*zVal);
                        ptCam1_final[0] = (ptCam1[0] + pMat1_(0,2)*zVal) / scaling; //scaling by value s = z_c
                        ptCam1_final[1] = (ptCam1[1] + pMat1_(1,2)*zVal) / scaling; //scaling by value s = z_c

                        if (!(scaling > 0.0) || (ptCam1_final[0] > maxN[0]) || (ptCam1_final[0] < minN[0]) || (ptCam1_final[1] > maxM[0]) || (ptCam1_final[1] < minM[0]))
                        {
                            q++;
                            continue;
                        }

                        //check camera 2
                        scaling = (ptCam2[2] + pMat2_(2,2)*zVal);
                        ptCam2_final[0] = (ptCam2[0] + pMat2_(0,2)*zVal) / scaling; //scaling by value s = z_c
                        ptCam2_final[1] = (ptCam2[1] + pMat2_(1,2)*zVal) / scaling; //scaling by value s = z_c

                        if (!(scaling > 0.0) || (ptCam2_final[0] > maxN[1]) || (ptCam2_final[0] < minN[1]) || (ptCam2_final[1] > maxM[1]) || (ptCam2_final[1] < minM[1]))
                        {
                            q++;
                            continue;
                        }

                        phaseCam1 = bilinearinterp(phamap1, ptCam1_final[1], ptCam1_final[0], maxInterpolationDifference);
                        phaseCam2 = bilinearinterp(phamap2, ptCam2_final[1], ptCam2_final[0], maxInterpolationDifference);

                        /*if ((m == 253 && n == 814))
                        {
                            std::cout << "coords (m x n): (" << m << "," << n << ") cam:" << ptCam1_final << ", proj: " << ptCam2_final << ", phases: " << phaseCam1 << "; " << phaseCam2 << "; diff: " << (phaseCam1 - phaseCam2) << "\n" << std::endl;
                        }*/

                        if (!cvIsInf(phaseCam1) && !cvIsInf(phaseCam2))
                        {
                            tempPhaseDiff = std::abs(phaseCam1 - phaseCam2);
                            if (tempPhaseDiff < minPhaseDiff)
                            {
                                minPhaseDiffIdx = q;
                                minPhaseDiff = tempPhaseDiff;
                                zBestPos = zVal;
                            }
                        }

                        q++;
                    }

                    if (minPhaseDiffIdx >= 0) //something better found in this round
                    {
                        zInit += (minPhaseDiffIdx - 1) * intervalInc; //da fehlt vielleicht noch ein halbes interval
                    }
                    else //search again around the previously best position
                    {
                        zInit = zBestPos - intervalInc;
                    }
                    intervalInc = 2 * intervalInc / (intervalSteps - 1);
                    minPhaseDiffIdx = -1;

                    if (std::abs(minPhaseDiff - std::numeric_limits<double>::max()) < std::numeric_limits<double>::epsilon())
                    {
                        p = intervalSplit;
                    }
                } //p 0..intervalStep

                if (phaseDifferences)
                {
                    phaseDifferencesPtr[m*xyzSteps[0] + n] = minPhaseDiff;
                }

                if (outputFormat == 0)
                {
                    if (std::abs(minPhaseDiff) < maxPhaseDifference)
                    {
                        surfacePtr[m*xyzSteps[0] + n] = zBestPos;
                    }
                    else
                    {
                        surfacePtr[m*xyzSteps[0] + n] = std::numeric_limits<double>::quiet_NaN();
                    }
                }
                else
                {
                    surfacePtr[m*xyzSteps[0] + n] = ptWorld[0];
                    surfacePtrY[m*xyzSteps[0] + n] = ptWorld[1];
                        
                    if (std::abs(minPhaseDiff) < maxPhaseDifference)
                    {
                        surfacePtrZ[m*xyzSteps[0] + n] = zBestPos;
                    }
                    else
                    {
                        surfacePtrZ[m*xyzSteps[0] + n] = std::numeric_limits<double>::quiet_NaN();
                    }
                }

                if (outputColor)
                {
                    if (std::abs(minPhaseDiff) < maxPhaseDifference)
                    {
                        //check camera 1 again
                        scaling = (ptCam1[2] + pMat1_(2,2)*zBestPos);
                        ptCam1_final[0] = (ptCam1[0] + pMat1_(0,2)*zBestPos) / scaling; //scaling by value s = z_c
                        ptCam1_final[1] = (ptCam1[1] + pMat1_(1,2)*zBestPos) / scaling; //scaling by value s = z_c

                        outputColorPtr[m*xyzSteps[0] + n] = bilinearinterpColor(colormap, ptCam1_final[1], ptCam1_final[0]);        
                    }
                    else
                    {
                        outputColorPtr[m*xyzSteps[0] + n] = ito::Rgba32::zeros();
                    }    
                }

            } //m 0 .. xyzSteps[0]
        } //n 0 .. xyzSteps[1]

#if (useomp)
        }
#endif

        int sizes2[] = {xyzSteps[1], xyzSteps[0]};
        if (phaseDifferences)
        {
            *phaseDifferences = ito::DataObject(2, sizes2, ito::tFloat64, &phaseDifferences_, 1);
        }

        if (outputFormat == 0)
        {
            *output = ito::DataObject(2, sizes2, ito::tFloat64, &surface, 1);
            output->setAxisDescription(0, "y");
            output->setAxisDescription(1, "x");
            output->setValueDescription("z");
            output->setAxisOffset(0, -xyz0[1] / dxdydz[1]);
            output->setAxisOffset(1, -xyz0[0] / dxdydz[0]);
            output->setAxisScale(0, dxdydz[1]);
            output->setAxisScale(1, dxdydz[0]);
        }
        else
        {
            int sizes3[] = {3, xyzSteps[1], xyzSteps[0]};
            cv::Mat surfaceXYZ[] = { surface, surfaceY, surfaceZ };
            *output = ito::DataObject(3, sizes3, ito::tFloat64, surfaceXYZ, 3);
            output->setAxisDescription(1, "y");
            output->setAxisDescription(2, "x");
            output->setAxisOffset(1, -xyz0[1] / dxdydz[1]);
            output->setAxisOffset(2, -xyz0[0] / dxdydz[0]);
            output->setAxisScale(1, dxdydz[1]);
            output->setAxisScale(2, dxdydz[0]);
        }

        if (outputColor)
        {
            *outputColor = ito::DataObject(2, sizes2, ito::tRGBA32, &outputColor_, 1);
            outputColor->setAxisDescription(0, "y");
            outputColor->setAxisDescription(1, "x");
            outputColor->setValueDescription("z");
            outputColor->setAxisOffset(0, -xyz0[1] / dxdydz[1]);
            outputColor->setAxisOffset(1, -xyz0[0] / dxdydz[0]);
            outputColor->setAxisScale(0, dxdydz[1]);
            outputColor->setAxisScale(1, dxdydz[0]);
        }
    }
    
    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
const QString FringeProjCalib::reconstruct3CamsDoc = QObject::tr("reconstructs a depth or 3D image from the undistorted phase maps of two cameras and the projector. \n\
\n\
Matrices and poses are taken directly from calibRigid with the device order camera 1, camera 2, projector (cameraMatrices = AMats, \n\
rvecs = rvecsRel, tvecs = tvecsRel, the world coordinate system is then the one of camera 1). The phase maps have to be undistorted with the \n\
same camera matrices. The phase map of the projector is the phase that it should project at each of its pixels. \n\
\n\
The parameter devices selects what is used: 3: both cameras, 5: camera 1 and projector, 6: camera 2 and projector, 7: all three. \n\
Phase maps of devices that are not used can be omitted, matrices and poses must always be given for all three. \n\
\n\
With method = 0, the volume is searched along z like in reconstruct2Cams, for the position where the phase values of all devices match best. With all three devices, \n\
the sum (p1 - p2)^2 / 2 + projectorWeight * (p1 + p2 - 2 * pp)^2 / 2 is minimised (p1, p2: phases of the cameras, pp: phase of the projector). \n\
Errors of the projected phase (e.g. non-sinusoidal fringes) are the same in both cameras, hence they are only contained in the second part. \n\
projectorWeight = 1 treats all devices equally, with 0 the height comes from the two cameras only. In both cases the phase of the projector is used to \n\
reject wrong matches, and, if fillOneCamera is 1, points seen by one camera only are reconstructed from this camera and the projector. \n\
These points contain the full error of the projected phase, use usedDevices to identify them. \n\
\n\
With method = 1 (default), the phase maps of two devices are rectified first, such that corresponding points are in the same row. All positions with the \n\
same phase are determined in this row, and the projector selects the right one. With devices = 3, points with more than one possible position \n\
are not returned. \n\
\n\
If the projector was calibrated with the free-form correction (flags of calibRigid with 16), its result freeForm must be given as freeFormProjector. \n\
The phase maps are undistorted with the distortion coefficients as usual, the correction is applied to the phase map of the projector internally.");

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ ito::RetVal FringeProjCalib::reconstruct3CamsParams(QVector<ito::Param> *paramsMand, QVector<ito::Param> *paramsOpt, QVector<ito::Param> *paramsOut)
{
    ito::RetVal retval = prepareParamVectors(paramsMand, paramsOpt, paramsOut);
    if (retval.containsError()) return retval;

    const int in = ito::ParamBase::DObjPtr | ito::ParamBase::In;
    const int out = ito::ParamBase::DObjPtr | ito::ParamBase::In | ito::ParamBase::Out;

    paramsMand->append(ito::Param("cameraMatrices", in, NULL, tr("[3 x 3 x 3] float64 camera matrices of camera 1, camera 2 and the projector (AMats of calibRigid)").toLatin1().data()));
    paramsMand->append(ito::Param("rvecs", in, NULL, tr("[3 x 3] float64, each row is the rotation vector from world to the device (rvecsRel of calibRigid)").toLatin1().data()));
    paramsMand->append(ito::Param("tvecs", in, NULL, tr("[3 x 3] float64, each row is the translation from world to the device (tvecsRel of calibRigid)").toLatin1().data()));
    paramsMand->append(ito::Param("undistortedPhaseMap1", in, NULL, tr("phase map (undistorted) of camera 1").toLatin1().data()));
    paramsMand->append(ito::Param("undistortedPhaseMap2", in, NULL, tr("phase map (undistorted) of camera 2").toLatin1().data()));
    paramsMand->append(ito::Param("undistortedPhaseMapProjector", in, NULL, tr("phase map (undistorted) of the projector").toLatin1().data()));
    paramsMand->append(ito::Param("output", out, NULL, tr("resulting matrix").toLatin1().data()));
    paramsMand->append(ito::Param("worldOrigin1", ito::ParamBase::DoubleArray | ito::ParamBase::In, NULL, tr("(x0, y0, z0) in world coordinate as starting point for the search algorithm").toLatin1().data()));
    paramsMand->append(ito::Param("worldOrigin2", ito::ParamBase::DoubleArray | ito::ParamBase::In, NULL, tr("(x1, y1, z1) in world coordinate as end point for the search algorithm").toLatin1().data()));
    paramsMand->append(ito::Param("nrOfSteps", ito::ParamBase::IntArray | ito::ParamBase::In, NULL, tr("(numPointsX, numPointsY, numPointsZ) for the search algorithm").toLatin1().data()));
    paramsMand->append(ito::Param("nrOfIntervalSplits", ito::ParamBase::Int | ito::ParamBase::In, 1, 1000, 6, tr("number of interval splits, each one reduces the search interval by the factor 2 / (nrOfSteps[2] - 1)").toLatin1().data()));

    paramsOpt->append(ito::Param("outputFormat", ito::ParamBase::Int | ito::ParamBase::In, 0, new ito::IntMeta(0, 1), tr("0: regular [m x n] grid matrix with z-values, 1: [3 x m x n] point matrix with (x,y,z)").toLatin1().data()));
    paramsOpt->append(ito::Param("phaseDifferences", out, NULL, tr("[m x n] float64 matrix with the largest remaining phase difference between the used devices").toLatin1().data()));
    paramsOpt->append(ito::Param("maxPhaseDifference", ito::ParamBase::Double | ito::ParamBase::In, 0.0, std::numeric_limits<double>::max(), 2.0, tr("maximum phase difference between any two of the used devices").toLatin1().data()));
    paramsOpt->append(ito::Param("maxInterpolationDifference", ito::ParamBase::Double | ito::ParamBase::In, -1.0, std::numeric_limits<double>::max(), -1.0, tr("no interpolation between neighboured pixels of a phase map if their phase differs by more than this value (phase jump), -1: use maxPhaseDifference").toLatin1().data()));
    paramsOpt->append(ito::Param("devices", ito::ParamBase::Int | ito::ParamBase::In, 3, 7, 7, tr("devices to use, sum of 1: camera 1, 2: camera 2, 4: projector. At least two are necessary (3, 5, 6 or 7)").toLatin1().data()));
    paramsOpt->append(ito::Param("projectorWeight", ito::ParamBase::Double | ito::ParamBase::In, 0.0, 1.0, 0.1, tr("influence of the projector on the height if all devices are used, 0: height from the two cameras only, 1: all devices equal").toLatin1().data()));
    paramsOpt->append(ito::Param("fillOneCamera", ito::ParamBase::Int | ito::ParamBase::In, 0, 1, 1, tr("1: if all devices are used, points seen by one camera only are reconstructed from this camera and the projector, 0: these points are NaN").toLatin1().data()));
    paramsOpt->append(ito::Param("usedDevices", out, NULL, tr("[m x n] uint8 matrix with the devices used for each point (same values as devices, 0: no result)").toLatin1().data()));
    paramsOpt->append(ito::Param("projectorPhaseError", out, NULL, tr("[m x n] float64 matrix with the mean phase of both cameras minus the phase of the projector, NaN where not all three devices are used").toLatin1().data()));
    paramsOpt->append(ito::Param("method", ito::ParamBase::Int | ito::ParamBase::In, 0, 1, 1, tr("0: search in the volume along z, 1: search in rectified phase maps (faster, ambiguous points are removed. nrOfSteps[2] and nrOfIntervalSplits are not used)").toLatin1().data()));
    paramsOpt->append(ito::Param("freeFormProjector", in, NULL, tr("[1 x 22] float64, free-form correction of the projector from calibRigid (flags with 16). Must be given if the projector was calibrated with it").toLatin1().data()));

    return retval;
}

//----------------------------------------------------------------------------------------------------------------------------------
//! search along z for one point (x, y) of reconstruct3Cams
struct InverseSearch
{
    cv::Matx34d P[3];           //!< projection matrices of camera 1, camera 2 and projector
    const cv::Mat *phase[3];    //!< undistorted phase maps
    double maxInterpolationDifference;
    double maxPhaseDifference;
    double projectorWeight;
    double z0, dz;
    int steps, splits;

    //! phases of the used devices at a point, false if one of them has no value there
    bool phases(const double x, const double y, const double z, const int devices, double p[3]) const
    {
        for (int d = 0; d < 3; ++d)
        {
            if (!(devices & (1 << d)))
            {
                continue;
            }
            const cv::Vec3d q = P[d] * cv::Vec4d(x, y, z, 1.0);
            const double u = q[0] / q[2];
            const double v = q[1] / q[2];
            if (!(q[2] > 0.0 && u >= 0.0 && v >= 0.0 && u <= phase[d]->cols - 1 && v <= phase[d]->rows - 1))
            {
                return false;
            }
            p[d] = FringeProjCalib::bilinearinterp(phase[d], v, u, maxInterpolationDifference);
            if (cvIsInf(p[d]) || cvIsNaN(p[d]))
            {
                return false;
            }
        }
        return true;
    }

    double cost(const double p[3], const int devices) const
    {
        switch (devices)
        {
        case 3:
            return (p[0] - p[1]) * (p[0] - p[1]);
        case 5:
            return (p[0] - p[2]) * (p[0] - p[2]);
        case 6:
            return (p[1] - p[2]) * (p[1] - p[2]);
        default:
            return 0.5 * (p[0] - p[1]) * (p[0] - p[1]) + 0.5 * projectorWeight * (p[0] + p[1] - 2.0 * p[2]) * (p[0] + p[1] - 2.0 * p[2]);
        }
    }

    //! returns true if a position was found where the phases of all given devices match
    bool search(const double x, const double y, const int devices, double &z, double &difference, double p[3]) const
    {
        double start = z0;
        double inc = dz;
        double best = std::numeric_limits<double>::infinity();
        double cur[3] = { 0.0, 0.0, 0.0 };

        for (int s = 0; s < splits; ++s)
        {
            for (int i = 0; i < steps; ++i)
            {
                const double zi = start + i * inc;
                if (phases(x, y, zi, devices, cur))
                {
                    const double c = cost(cur, devices);
                    if (c < best)
                    {
                        best = c;
                        z = zi;
                        for (int d = 0; d < 3; ++d) p[d] = cur[d];
                    }
                }
            }
            if (cvIsInf(best))
            {
                return false;
            }
            start = z - inc;
            inc = 2.0 * inc / (steps - 1);
        }

        difference = 0.0;
        for (int a = 0; a < 3; ++a)
        {
            for (int b = a + 1; b < 3; ++b)
            {
                if ((devices & (1 << a)) && (devices & (1 << b)))
                {
                    difference = std::max(difference, std::abs(p[a] - p[b]));
                }
            }
        }
        return difference < maxPhaseDifference;
    }
};

//----------------------------------------------------------------------------------------------------------------------------------
/*static*/ ito::RetVal FringeProjCalib::reconstruct3Cams(QVector<ito::ParamBase> *paramsMand, QVector<ito::ParamBase> *paramsOpt, QVector<ito::ParamBase> * /*paramsOut*/)
{
    ito::RetVal retval = ito::retOk;

    const ito::DataObject *cameraMatrices = paramsMand->at(0).getVal<const ito::DataObject*>();
    ito::DataObject *output = paramsMand->at(6).getVal<ito::DataObject*>();
    const int outputFormat = paramsOpt->at(0).getVal<int>();
    ito::DataObject *phaseDifferences = paramsOpt->at(1).getVal<ito::DataObject*>();
    const int devices = paramsOpt->at(4).getVal<int>();
    const bool fillOneCamera = paramsOpt->at(6).getVal<int>() != 0;
    ito::DataObject *usedDevices = paramsOpt->at(7).getVal<ito::DataObject*>();
    ito::DataObject *projectorPhaseError = paramsOpt->at(8).getVal<ito::DataObject*>();

    if (devices != 3 && devices != 5 && devices != 6 && devices != 7)
    {
        return ito::RetVal(ito::retError, 0, tr("devices must be 3, 5, 6 or 7").toLatin1().data());
    }
    if (!output)
    {
        return ito::RetVal(ito::retError, 0, tr("output must be given").toLatin1().data());
    }
    if (!cameraMatrices || cameraMatrices->getDims() != 3 || cameraMatrices->getSize(0) != 3 || cameraMatrices->getSize(1) != 3 || cameraMatrices->getSize(2) != 3 || cameraMatrices->getType() != ito::tFloat64)
    {
        return ito::RetVal(ito::retError, 0, tr("cameraMatrices must be a [3 x 3 x 3] float64 data object").toLatin1().data());
    }

    const ito::DataObject rvecs = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(1).getVal<const ito::DataObject*>(), "rvecs", ito::Range(3, 3), ito::Range(3, 3), retval, ito::tFloat64, 2, ito::tFloat32, ito::tFloat64);
    const ito::DataObject tvecs = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(2).getVal<const ito::DataObject*>(), "tvecs", ito::Range(3, 3), ito::Range(3, 3), retval, ito::tFloat64, 2, ito::tFloat32, ito::tFloat64);

    static const char *names[] = { "undistortedPhaseMap1", "undistortedPhaseMap2", "undistortedPhaseMapProjector" };
    ito::DataObject phaseMaps[3];
    for (int d = 0; d < 3; ++d)
    {
        if (devices & (1 << d))
        {
            const ito::Range anySize(2, std::numeric_limits<int>::max());
            phaseMaps[d] = ito::dObjHelper::squeezeConvertCheck2DDataObject(paramsMand->at(3 + d).getVal<const ito::DataObject*>(), names[d], anySize, anySize, retval, ito::tFloat64, 8, ito::tUInt8, ito::tInt8, ito::tUInt16, ito::tInt16, ito::tUInt32, ito::tInt32, ito::tFloat32, ito::tFloat64);
        }
    }
    if (!retval.containsError() && (devices & 4))
    {
        retval += applyFreeForm(paramsOpt->at(10).getVal<const ito::DataObject*>(), "freeFormProjector", phaseMaps[2]);
    }
    if (retval.containsError())
    {
        return retval;
    }

    if (paramsMand->at(7).getLen() != 3 || paramsMand->at(8).getLen() != 3 || paramsMand->at(9).getLen() != 3)
    {
        return ito::RetVal(ito::retError, 0, tr("worldOrigin1, worldOrigin2 and nrOfSteps must have three values").toLatin1().data());
    }
    const double *xyz0 = paramsMand->at(7).getVal<double*>();
    const double *xyz1 = paramsMand->at(8).getVal<double*>();
    const int *xyzSteps = paramsMand->at(9).getVal<int*>();
    if (xyzSteps[0] < 2 || xyzSteps[1] < 2 || xyzSteps[2] < 4)
    {
        return ito::RetVal(ito::retError, 0, tr("nrOfSteps must be >= 2 in x and y and >= 4 in z").toLatin1().data());
    }

    double inc[3];
    for (int i = 0; i < 3; ++i)
    {
        inc[i] = (xyz1[i] - xyz0[i]) / (xyzSteps[i] - 1);
    }

    const int method = paramsOpt->at(9).getVal<int>();
    InverseSearch inverse;
    rectifiedSearch::Device device[3];
    inverse.maxPhaseDifference = paramsOpt->at(2).getVal<double>();
    inverse.maxInterpolationDifference = paramsOpt->at(3).getVal<double>();
    if (inverse.maxInterpolationDifference < 0.0)
    {
        inverse.maxInterpolationDifference = inverse.maxPhaseDifference;
    }
    inverse.projectorWeight = paramsOpt->at(5).getVal<double>();
    inverse.z0 = xyz0[2];
    inverse.dz = inc[2];
    inverse.steps = xyzSteps[2];
    inverse.splits = paramsMand->at(10).getVal<int>();

    try
    {
        for (int d = 0; d < 3; ++d)
        {
            cv::Mat R, Rt(3, 4, CV_64FC1);
            cv::Rodrigues(rvecs.getCvPlaneMat(0)->row(d).t(), R);
            R.copyTo(Rt.colRange(0, 3));
            cv::Mat(tvecs.getCvPlaneMat(0)->row(d).t()).copyTo(Rt.col(3));
            inverse.P[d] = cv::Mat(*(cameraMatrices->getCvPlaneMat(cameraMatrices->seekMat(d))) * Rt);
            device[d].K = cv::Matx33d(*(cameraMatrices->getCvPlaneMat(cameraMatrices->seekMat(d))));
            device[d].R = cv::Matx33d(R);
            for (int i = 0; i < 3; ++i) device[d].t[i] = tvecs.getCvPlaneMat(0)->at<double>(d, i);
            device[d].phase = (devices & (1 << d)) ? phaseMaps[d].getCvPlaneMat(0) : NULL;
            inverse.phase[d] = (devices & (1 << d)) ? phaseMaps[d].getCvPlaneMat(0) : NULL;
        }
    }
    catch (cv::Exception &exc)
    {
        return ito::RetVal::format(ito::retError, 0, "%s", exc.err.c_str());
    }

    const double nan = std::numeric_limits<double>::quiet_NaN();
    cv::Mat surface(xyzSteps[1], xyzSteps[0], CV_64FC1, cv::Scalar(nan));
    cv::Mat difference(xyzSteps[1], xyzSteps[0], CV_64FC1, cv::Scalar(nan));
    cv::Mat phaseError(xyzSteps[1], xyzSteps[0], CV_64FC1, cv::Scalar(nan));
    cv::Mat used(xyzSteps[1], xyzSteps[0], CV_8UC1, cv::Scalar(0));

    if (method == 1)
    {
        rectifiedSearch::Volume volume;
        for (int i = 0; i < 3; ++i)
        {
            volume.origin[i] = xyz0[i];
            volume.inc[i] = inc[i];
            volume.steps[i] = xyzSteps[i];
        }

        // first the pair with the best result, then the missing points from one camera and the projector
        const int pairs[3] = { devices == 7 ? 7 : devices, devices == 7 && fillOneCamera ? 5 : 0, devices == 7 && fillOneCamera ? 6 : 0 };
        rectifiedSearch::Grid grids[3] = { rectifiedSearch::Grid(volume), rectifiedSearch::Grid(volume), rectifiedSearch::Grid(volume) };
        for (int i = 0; i < 3; ++i)
        {
            if (!pairs[i])
            {
                continue;
            }
            const rectifiedSearch::Settings settings = { inverse.maxInterpolationDifference, inverse.maxPhaseDifference, inverse.projectorWeight, pairs[i] == 3 };
            const char *error = rectifiedSearch::reconstruct(device[pairs[i] == 6 ? 1 : 0], device[(pairs[i] & 2) && pairs[i] != 6 ? 1 : 2], pairs[i] == 7 ? &device[2] : NULL, volume, settings, grids[i]);
            if (error)
            {
                return ito::RetVal(ito::retError, 0, error);
            }
        }

        for (int m = 0; m < xyzSteps[1]; ++m)
        {
            for (int n = 0; n < xyzSteps[0]; ++n)
            {
                int i = 0;
                if (!rectifiedSearch::valid(grids[0].z.at<double>(m, n)))
                {
                    // if both cameras match the projector, but not each other, none is reliable
                    const bool ok1 = rectifiedSearch::valid(grids[1].z.at<double>(m, n));
                    const bool ok2 = rectifiedSearch::valid(grids[2].z.at<double>(m, n));
                    if (ok1 == ok2)
                    {
                        continue;
                    }
                    i = ok1 ? 1 : 2;
                }
                surface.at<double>(m, n) = grids[i].z.at<double>(m, n);
                difference.at<double>(m, n) = grids[i].difference.at<double>(m, n);
                phaseError.at<double>(m, n) = grids[i].error.at<double>(m, n);
                used.at<uchar>(m, n) = (uchar)pairs[i];
            }
        }
    }

#if (useomp)
    #pragma omp parallel for schedule(guided) num_threads(ito::AddInBase::getMaximumThreadCount())
#endif
    for (int m = 0; m < (method == 0 ? xyzSteps[1] : 0); ++m)
    {
        const double y = xyz0[1] + m * inc[1];
        for (int n = 0; n < xyzSteps[0]; ++n)
        {
            const double x = xyz0[0] + n * inc[0];
            double z = nan, diff = nan;
            double p[3] = { 0.0, 0.0, 0.0 };
            int result = inverse.search(x, y, devices, z, diff, p) ? devices : 0;

            if (devices == 7 && result == 7)
            {
                phaseError.at<double>(m, n) = 0.5 * (p[0] + p[1]) - p[2];
            }
            else if (devices == 7 && fillOneCamera)
            {
                // one camera does not see this point. If both cameras match the projector, but at different positions, none is reliable
                double z1, z2, diff1, diff2, tmp[3];
                const bool ok1 = inverse.search(x, y, 5, z1, diff1, tmp);
                const bool ok2 = inverse.search(x, y, 6, z2, diff2, tmp);
                if (ok1 != ok2)
                {
                    result = ok1 ? 5 : 6;
                    z = ok1 ? z1 : z2;
                    diff = ok1 ? diff1 : diff2;
                }
            }

            difference.at<double>(m, n) = diff;
            if (result)
            {
                surface.at<double>(m, n) = z;
                used.at<uchar>(m, n) = (uchar)result;
            }
        }
    }

    const int sizes[] = { 3, xyzSteps[1], xyzSteps[0] };
    std::vector<ito::DataObject*> images; // all [m x n] results, they get the same axes
    if (outputFormat == 0)
    {
        *output = ito::DataObject(2, &sizes[1], ito::tFloat64, &surface, 1);
        output->setValueDescription("z");
        images.push_back(output);
    }
    else
    {
        cv::Mat xyz[3];
        xyz[0].create(xyzSteps[1], xyzSteps[0], CV_64FC1);
        xyz[1].create(xyzSteps[1], xyzSteps[0], CV_64FC1);
        xyz[2] = surface;
        for (int m = 0; m < xyzSteps[1]; ++m)
        {
            for (int n = 0; n < xyzSteps[0]; ++n)
            {
                xyz[0].at<double>(m, n) = xyz0[0] + n * inc[0];
                xyz[1].at<double>(m, n) = xyz0[1] + m * inc[1];
            }
        }
        *output = ito::DataObject(3, sizes, ito::tFloat64, xyz, 3);
        images.push_back(output);
    }
    if (phaseDifferences)
    {
        *phaseDifferences = ito::DataObject(2, &sizes[1], ito::tFloat64, &difference, 1);
        images.push_back(phaseDifferences);
    }
    if (projectorPhaseError)
    {
        *projectorPhaseError = ito::DataObject(2, &sizes[1], ito::tFloat64, &phaseError, 1);
        images.push_back(projectorPhaseError);
    }
    if (usedDevices)
    {
        *usedDevices = ito::DataObject(2, &sizes[1], ito::tUInt8, &used, 1);
        images.push_back(usedDevices);
    }
    for (size_t i = 0; i < images.size(); ++i)
    {
        const int axis = images[i]->getDims() - 2;
        images[i]->setAxisDescription(axis, "y");
        images[i]->setAxisDescription(axis + 1, "x");
        images[i]->setAxisOffset(axis, -xyz0[1] / inc[1]);
        images[i]->setAxisOffset(axis + 1, -xyz0[0] / inc[0]);
        images[i]->setAxisScale(axis, inc[1]);
        images[i]->setAxisScale(axis + 1, inc[0]);
    }

    return retval;
}

//-------------------------------------------------------------------------------------------------------------------------------------------------
/*static*/ double FringeProjCalib::bilinearinterp(const cv::Mat *dblMatrix, const double &rowPos, const double &colPos, const double &maxDiff)
{
    double X1Y1, X2Y1, X1Y2, X2Y2, DX1, DX2, DY1, DY2;
    long row1, col1, row2, col2;
    //double denominator, val;

    assert((rowPos < dblMatrix->rows) && (colPos < dblMatrix->cols) && (rowPos >= 0) && (colPos >= 0));

    if (rowPos < (dblMatrix->rows - 1))
    {
        row1 = (long)floor(rowPos);
        row2 = row1 + 1; //(long)floor(rowPos+1);
    }
    else
    {
        row1 = (long)floor(rowPos-1);
        row2 = row1 + 1; //(long)floor(rowPos);
    }

    if (colPos < (dblMatrix->cols - 1))
    {
        col1 = (long)floor(colPos);
        col2 = col1 + 1; //(long)floor(colPos+1);
    }
    else
    {
        col1 = (long)floor(colPos-1);
        col2 = col1 + 1; //(long)floor(colPos);
    }

    const ito::float64* rowPtr1 = (const ito::float64*)dblMatrix->ptr(row1);
    const ito::float64* rowPtr2 = (const ito::float64*)dblMatrix->ptr(row2);
    X1Y1 = rowPtr1[col1];
    X1Y2 = rowPtr1[col2];
    X2Y1 = rowPtr2[col1];
    X2Y2 = rowPtr2[col2];

    if (cvIsNaN(X1Y1) || cvIsNaN(X1Y2) || cvIsNaN(X2Y1) || cvIsNaN(X2Y2))
    {
        return std::numeric_limits<double>::infinity();
    }

    if (std::abs(X1Y1 - X2Y2) > maxDiff || std::abs(X1Y2 - X2Y1) > maxDiff) //too big difference, use nearest
    {
        row1 = qBound(0, (int)floor(rowPos+0.5), dblMatrix->rows - 1);
        col1 = qBound(0, (int)floor(colPos+0.5), dblMatrix->cols - 1);
        return ((const ito::float64*)dblMatrix->ptr(row1))[col1];
    }

    //denominator = 1.0 / ((row2 - row1) * (col2 - col1));
    DX1 = rowPos - row1;
    DX2 = row2 - rowPos;
    DY1 = colPos - col1;
    DY2 = col2 - colPos;

    //val = denominator * (X1Y1 * DX2 * DY2 + X2Y1 * DX1 * DY2 + X1Y2 * DX2 * DY1    + X2Y2 * DX1 * DY1);

    return (X1Y1 * DX2 * DY2 + X2Y1 * DX1 * DY2 + X1Y2 * DX2 * DY1 + X2Y2 * DX1 * DY1);
}

//-------------------------------------------------------------------------------------------------------------------------------------------------
/*static*/ ito::Rgba32 FringeProjCalib::bilinearinterpColor(const cv::Mat *fourChnMatrix, const double &rowPos, const double &colPos)
{
    ito::Rgba32 X1Y1, X2Y1, X1Y2, X2Y2;
    double DX1, DX2, DY1, DY2;
    long row1, col1, row2, col2;
    //double denominator;
    ito::Rgba32 val;
    
    assert((rowPos < fourChnMatrix->rows) && (colPos < fourChnMatrix->cols) && (rowPos >= 0) && (colPos >= 0));

    if (rowPos < (fourChnMatrix->rows - 1))
    {
        row1 = (long)floor(rowPos);
        row2 = row1 + 1; //(long)floor(rowPos+1);
    }
    else
    {
        row1 = (long)floor(rowPos-1);
        row2 = row1 + 1; //(long)floor(rowPos);
    }

    if (colPos < (fourChnMatrix->cols - 1))
    {
        col1 = (long)floor(colPos);
        col2 = col1 + 1; //(long)floor(colPos+1);
    }
    else
    {
        col1 = (long)floor(colPos-1);
        col2 = col1 + 1; //(long)floor(colPos);
    }
    const ito::Rgba32* rowPtr1 = (const ito::Rgba32*)fourChnMatrix->ptr(row1);
    const ito::Rgba32* rowPtr2 = (const ito::Rgba32*)fourChnMatrix->ptr(row2);
    X1Y1 = rowPtr1[col1];
    X1Y2 = rowPtr1[col2];
    X2Y1 = rowPtr2[col1];
    X2Y2 = rowPtr2[col2];

    //denominator = 1.0 / ((row2 - row1) * (col2 - col1));
    DX1 = rowPos - row1;
    DX2 = row2 - rowPos;
    DY1 = colPos - col1;
    DY2 = col2 - colPos;

    double fac1 = /*denominator * */DX2 * DY2;
    double fac2 = /*denominator * */DX1 * DY2;
    double fac3 = /*denominator * */DX2 * DY1;
    double fac4 = /*denominator * */DX1 * DY1;

    val.r = X1Y1.r * fac1 + X2Y1.r * fac2 + X1Y2.r * fac3 + X2Y2.r * fac4;
    val.b = X1Y1.b * fac1 + X2Y1.b * fac2 + X1Y2.b * fac3 + X2Y2.b * fac4;
    val.g = X1Y1.g * fac1 + X2Y1.g * fac2 + X1Y2.g * fac3 + X2Y2.g * fac4;
    val.a = X1Y1.a * fac1 + X2Y1.a * fac2 + X1Y2.a * fac3 + X2Y2.a * fac4;

    return val;
}
