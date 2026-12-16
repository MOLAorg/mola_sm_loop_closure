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

/**
 * @file   test_keyframe_metadata_bbox.cpp
 * @brief  The frame bounding box read from the metadata comment of a keyframe,
 *         in every form the odometry has written it.
 */

#include <gtest/gtest.h>
#include <mola_sm_loop_closure/common/obs_helpers.h>
#include <mrpt/obs/CObservationComment.h>

#include <string>

namespace
{
mrpt::obs::CSensoryFrame frame_with_comment(const std::string& text, const std::string& label)
{
    auto c         = mrpt::obs::CObservationComment::Create();
    c->sensorLabel = label;
    c->text        = text;
    mrpt::obs::CSensoryFrame sf;
    sf.insert(c);
    return sf;
}

void expect_box(const mrpt::obs::CSensoryFrame& sf)
{
    const auto box = mola::lc_common::keyframe_metadata_bbox(sf);
    ASSERT_TRUE(box.has_value());
    EXPECT_DOUBLE_EQ(box->first.x, -1.5);
    EXPECT_DOUBLE_EQ(box->first.y, -2.0);
    EXPECT_DOUBLE_EQ(box->first.z, -0.25);
    EXPECT_DOUBLE_EQ(box->second.x, 4.0);
    EXPECT_DOUBLE_EQ(box->second.y, 5.5);
    EXPECT_DOUBLE_EQ(box->second.z, 2.0);
}
}  // namespace

TEST(KeyframeMetadataBbox, QuotedInTheYamlText)
{
    // Single or double quotes of the YAML text: the string is the vector.
    expect_box(frame_with_comment(
        "frame_bbox_min: '[-1.5 -2 -0.25]'\nframe_bbox_max: '[4 5.5 2]'\n", "metadata"));
    expect_box(frame_with_comment(
        "frame_bbox_min: \"[-1.5 -2 -0.25]\"\nframe_bbox_max: \"[4 5.5 2]\"\n", "metadata"));
}

TEST(KeyframeMetadataBbox, SingleQuotesInsideTheString)
{
    // The vector with its single quotes inside the string, as some maps hold it:
    expect_box(frame_with_comment(
        "frame_bbox_min: \"'[-1.5 -2 -0.25]'\"\nframe_bbox_max: \"'[4 5.5 2]'\"\n", "metadata"));
}

TEST(KeyframeMetadataBbox, CommentOfAnyLabelInOlderMaps)
{
    expect_box(frame_with_comment(
        "frame_bbox_min: '[-1.5 -2 -0.25]'\nframe_bbox_max: '[4 5.5 2]'\n", "comment"));
}

TEST(KeyframeMetadataBbox, MetadataLabelBeforeOtherComments)
{
    // Another comment first: the one labeled "metadata" is used.
    auto sf         = frame_with_comment("just a comment", "comment");
    auto md         = mrpt::obs::CObservationComment::Create();
    md->sensorLabel = "metadata";
    md->text        = "frame_bbox_min: '[-1.5 -2 -0.25]'\nframe_bbox_max: '[4 5.5 2]'\n";
    sf.insert(md);
    expect_box(sf);
}

TEST(KeyframeMetadataBbox, NoBox)
{
    using mola::lc_common::keyframe_metadata_bbox;
    EXPECT_FALSE(keyframe_metadata_bbox(mrpt::obs::CSensoryFrame()).has_value());
    // Other keys only:
    EXPECT_FALSE(keyframe_metadata_bbox(frame_with_comment("place:\n  id: 3\n", "metadata")));
    // Not a YAML map:
    EXPECT_FALSE(keyframe_metadata_bbox(frame_with_comment("just a comment", "metadata")));
    // A malformed vector:
    EXPECT_FALSE(keyframe_metadata_bbox(frame_with_comment(
        "frame_bbox_min: '[-1.5 -2]'\nframe_bbox_max: '[4 5.5 2]'\n", "metadata")));
    EXPECT_FALSE(keyframe_metadata_bbox(frame_with_comment(
        "frame_bbox_min: [1, 2, 3]\nframe_bbox_max: '[4 5.5 2]'\n", "metadata")));
}
