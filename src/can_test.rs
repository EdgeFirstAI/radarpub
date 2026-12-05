// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2025 Au-Zone Technologies. All Rights Reserved.

use super::*;

#[test]
fn test_load_data_rejects_short_frame() {
    // A classic CAN frame can carry 0-8 data bytes (its DLC); any
    // frame shorter than 8 bytes from another device sharing the bus
    // (or a bus-noise/EMI event) must not be dereferenced as an
    // 8-byte radar word.
    let short = [0x62, 0xC1, 0x40, 0x55, 0x03, 0xD8, 0x0D]; // 7 bytes
    assert_eq!(load_data(&short), None);
