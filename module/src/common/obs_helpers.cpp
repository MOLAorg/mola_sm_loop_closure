/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/
#include <mola_sm_loop_closure/common/obs_helpers.h>
#include <mrpt/containers/yaml.h>
#include <mrpt/obs/CObservation2DRangeScan.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/obs/CObservationVelodyneScan.h>

#include <memory>
#include <string>

namespace mola::lc_common
{
namespace
{
// A vector read from its string, with or without single quotes around it.
std::optional<mrpt::math::TPoint3D> point_from_metadata(const mrpt::containers::yaml& value)
{
    if (!value.isScalar())
    {
        return std::nullopt;
    }
    auto s = value.as<std::string>();
    if (s.size() >= 2 && s.front() == '\'' && s.back() == '\'')
    {
        s = s.substr(1, s.size() - 2);
    }
    try
    {
        return mrpt::math::TPoint3D::FromString(s);
    }
    catch (const std::exception&)
    {
        return std::nullopt;
    }
}
}  // namespace

bool frame_has_mapping_observations(const mrpt::obs::CSensoryFrame& sf)
{
    if (sf.getObservationByClass<mrpt::obs::CObservationPointCloud>())
    {
        return true;
    }
    if (sf.getObservationByClass<mrpt::obs::CObservation2DRangeScan>())
    {
        return true;
    }
    if (sf.getObservationByClass<mrpt::obs::CObservation3DRangeScan>())
    {
        return true;
    }
    if (sf.getObservationByClass<mrpt::obs::CObservationVelodyneScan>())
    {
        return true;
    }
    return false;
}

std::optional<mrpt::Clock::time_point> sf_timestamp(const mrpt::obs::CSensoryFrame& sf)
{
    for (const auto& o : sf)
    {
        if (!o)
        {
            continue;
        }
        if (o->timestamp == mrpt::Clock::time_point())
        {
            continue;
        }
        return o->timestamp;
    }
    return {};
}

std::optional<std::pair<mrpt::math::TPoint3D, mrpt::math::TPoint3D>> keyframe_metadata_bbox(
    const mrpt::obs::CSensoryFrame& sf)
{
    std::shared_ptr<const mrpt::obs::CObservationComment> metadata;
    for (const auto& obs : sf)
    {
        const auto oc = std::dynamic_pointer_cast<const mrpt::obs::CObservationComment>(obs);
        if (!oc)
        {
            continue;
        }
        if (oc->sensorLabel == "metadata")
        {
            metadata = oc;
            break;
        }
        if (!metadata)
        {
            metadata = oc;
        }
    }
    if (!metadata)
    {
        return std::nullopt;
    }
    mrpt::containers::yaml yml;
    try
    {
        yml = mrpt::containers::yaml::FromText(metadata->text);
    }
    catch (const std::exception&)
    {
        return std::nullopt;
    }
    if (!yml.isMap() || !yml.has("frame_bbox_min") || !yml.has("frame_bbox_max"))
    {
        return std::nullopt;
    }
    const auto pMin = point_from_metadata(yml["frame_bbox_min"]);
    const auto pMax = point_from_metadata(yml["frame_bbox_max"]);
    if (!pMin || !pMax)
    {
        return std::nullopt;
    }
    return std::make_pair(*pMin, *pMax);
}

}  // namespace mola::lc_common
