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
#pragma once

#include <mrpt/math/TPoint3D.h>
#include <mrpt/obs/CSensoryFrame.h>

#include <optional>
#include <utility>

namespace mola::lc_common
{
bool frame_has_mapping_observations(const mrpt::obs::CSensoryFrame& sf);

std::optional<mrpt::Clock::time_point> sf_timestamp(const mrpt::obs::CSensoryFrame& sf);

/** The frame bounding box (min, max) in the metadata comment of a keyframe, if it
 *  has one: the strings `frame_bbox_min` and `frame_bbox_max`, as "[x y z]". Some
 *  maps hold them with single quotes around the vector, as "'[x y z]'": those are
 *  read too. The comment labelled "metadata" is used; maps from before that label
 *  give the first comment of any label. A comment that is not a YAML map, lacks
 *  the keys, or has a malformed vector, gives no box. */
std::optional<std::pair<mrpt::math::TPoint3D, mrpt::math::TPoint3D>> keyframe_metadata_bbox(
    const mrpt::obs::CSensoryFrame& sf);

}  // namespace mola::lc_common
