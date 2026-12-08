// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Johns Hopkins University
#ifndef DVRK_DATA_GST_RECTIFY_HPP
#define DVRK_DATA_GST_RECTIFY_HPP

// Register the process-local dvrkrectify GStreamer element. It accepts BGR
// frames and properties calibration-file (path) and right-eye (boolean).
bool register_rectify_element();
#endif
