/* ********************************************************************
    Plugin "PCLTools" for itom software
    URL: http://www.uni-stuttgart.de/ito
    Copyright (C) 2023, Institut für Technische Optik (ITO),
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

#ifndef PCLMODELFITINLIERS_H
#define PCLMODELFITINLIERS_H

/* Inlier definition and refinement of the fits with pcl::SACSegmentation.

PCL defines the inliers of a cylinder or cone by one sum of a length and an angle in rad:

    (1 - w) * distance + w * angle between the normals < threshold

The effect of the threshold therefore depends on the unit of the coordinates. The classes in this file replace this by
two separate limits: distance < threshold and angle between the normals <= maximum angle.
*/

#include <pcl/sample_consensus/sac_model_cylinder.h>
#include <pcl/sample_consensus/sac_model_cone.h>
#include <pcl/segmentation/sac_segmentation.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace pclFitInliers
{

//-------------------------------------------------------------------------------------
//! distance of a point from the model surface and normal vector of the model at this point (not normalized)
inline double distanceAndNormal(
    pcl::SacModel modelType, const Eigen::VectorXf &coeffs, const Eigen::Vector3f &point, Eigen::Vector3f &normal)
{
    const Eigen::Vector3f origin = coeffs.segment<3>(0);
    const Eigen::Vector3f axis = coeffs.segment<3>(3).normalized();
    const float along = (point - origin).dot(axis);
    const Eigen::Vector3f radial = point - origin - along * axis;
    const float axisDistance = radial.norm();

    if (modelType == pcl::SACMODEL_CONE) // origin: apex, coeffs[6]: opening angle
    {
        const Eigen::Vector3f toApex = along > 0 ? Eigen::Vector3f(-axis) : axis;
        normal = std::sin(coeffs[6]) * toApex + std::cos(coeffs[6]) * radial.normalized();
        return std::abs(axisDistance - std::tan(coeffs[6]) * std::abs(along)); // same definition as in PCL
    }

    normal = radial;
    return std::abs(axisDistance - coeffs[6]); // cylinder, coeffs[6]: radius
}

//-------------------------------------------------------------------------------------
//! Cylinder or cone model of PCL with separate limits for the distance and for the angle between the normals
template <typename Model, typename PointT> class SeparateLimitsModel : public Model
{
public:
    SeparateLimitsModel(const Model &source, double maxNormalAngle) :
        Model(source.getInputCloud()), m_checkNormals(maxNormalAngle < M_PI / 2),
        m_minCos((float)std::cos(maxNormalAngle))
    {
        Model::operator=(source);
        this->setNormalDistanceWeight(0.0);
    }

    void selectWithinDistance(
        const Eigen::VectorXf &coeffs, const double threshold, pcl::Indices &inliers) override
    {
        inliers.clear();
        this->error_sqr_dists_.clear();

        if (!this->isModelValid(coeffs))
        {
            return;
        }

        double distance;
        for (const auto &index : *this->indices_)
        {
            if (isInlier(coeffs, threshold, index, distance))
            {
                inliers.push_back(index);
                this->error_sqr_dists_.push_back(distance);
            }
        }
    }

    std::size_t countWithinDistance(const Eigen::VectorXf &coeffs, const double threshold) const override
    {
        if (!this->isModelValid(coeffs))
        {
            return 0;
        }

        std::size_t count = 0;
        double distance;
        for (const auto &index : *this->indices_)
        {
            count += isInlier(coeffs, threshold, index, distance) ? 1 : 0;
        }
        return count;
    }

private:
    bool isInlier(const Eigen::VectorXf &coeffs, double threshold, pcl::index_t index, double &distance) const
    {
        const PointT &point = (*this->input_)[index];
        Eigen::Vector3f modelNormal;
        distance = distanceAndNormal(this->getModelType(), coeffs, point.getVector3fMap(), modelNormal);

        if (!(distance < threshold)) // also true for NaN
        {
            return false;
        }

        if (!m_checkNormals)
        {
            return true;
        }

        // the sign of the normals is arbitrary
        const Eigen::Vector3f pointNormal = (*this->normals_)[index].getNormalVector3fMap();
        return std::abs(pointNormal.dot(modelNormal)) >= m_minCos * pointNormal.norm() * modelNormal.norm();
    }

    bool m_checkNormals;
    float m_minCos;
};

//-------------------------------------------------------------------------------------
//! pcl::SACSegmentationFromNormals that can use separate limits for cylinders and cones
template <typename PointT> class Segmentation : public pcl::SACSegmentationFromNormals<PointT, PointT>
{
public:
    explicit Segmentation(bool random) : pcl::SACSegmentationFromNormals<PointT, PointT>(random)
    {
    }

    //! maxNormalAngle in rad, pi/2 or more: the normals are not considered
    void setSeparateLimits(double maxNormalAngle)
    {
        m_separateLimits = true;
        m_maxNormalAngle = maxNormalAngle;
    }

protected:
    bool initSACModel(const int modelType) override
    {
        if (!pcl::SACSegmentationFromNormals<PointT, PointT>::initSACModel(modelType))
        {
            return false;
        }

        if (m_separateLimits && modelType == pcl::SACMODEL_CYLINDER)
        {
            replaceModel<pcl::SampleConsensusModelCylinder<PointT, PointT>>();
        }
        else if (m_separateLimits && modelType == pcl::SACMODEL_CONE)
        {
            replaceModel<pcl::SampleConsensusModelCone<PointT, PointT>>();
        }
        return true;
    }

private:
    template <typename Model> void replaceModel()
    {
        // model_ is private in SACSegmentationFromNormals, but protected in its base class
        auto &model = pcl::SACSegmentation<PointT>::model_;
        const auto source = pcl::static_pointer_cast<Model>(model);
        model.reset(new SeparateLimitsModel<Model, PointT>(*source, m_maxNormalAngle));
    }

    bool m_separateLimits = false;
    double m_maxNormalAngle = M_PI / 2;
};

//-------------------------------------------------------------------------------------
//! Repeats the least-squares fit to the inliers and the selection of the inliers until the inliers do not change.
/*
PCL does both only once. If a fit violates the given limits (e.g. of the radius), the result before is kept.
*/
template <typename PointT>
void refine(
    const pcl::SACSegmentation<PointT> &seg, double threshold, int maxRefinements, pcl::PointIndices &inliers,
    pcl::ModelCoefficients &coefficients)
{
    const auto model = seg.getModel();

    for (int i = 0; i < maxRefinements && model && !inliers.indices.empty(); ++i)
    {
        const Eigen::VectorXf current =
            Eigen::Map<const Eigen::VectorXf>(coefficients.values.data(), coefficients.values.size());
        Eigen::VectorXf refined = current;
        pcl::Indices newInliers;

        model->optimizeModelCoefficients(inliers.indices, current, refined);
        model->selectWithinDistance(refined, threshold, newInliers);

        if (newInliers.empty())
        {
            break;
        }

        const bool stable = newInliers == inliers.indices;
        coefficients.values.assign(refined.data(), refined.data() + refined.size());
        inliers.indices.swap(newInliers);

        if (stable)
        {
            break;
        }
    }
}

} // end namespace pclFitInliers

#endif
