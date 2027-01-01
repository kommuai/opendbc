from opendbc.dbc.generator.kommu._radar_common import radar_header


def generate():
  legacy = """VERSION ""


""" + radar_header("RADAR")
  seal6 = """VERSION ""

# BYD Seal 6 front radar (CAN-FD bus 1).
# The 16 CAN frames at 0x670..0x67f each carry two radar records.
# Retain the record layout and validity bits verified on the November 2026 Seal 6 routes.

""" + radar_header("RADAR") + """BO_ 1614 RADAR_STATUS_A: 8 RADAR
 SG_ SCAN_INDEX : 0|8@1+ (1,0) [0|255] "" XXX

BO_ 1647 RADAR_STATUS_B: 16 RADAR
 SG_ STATUS_INDEX : 0|8@1+ (1,0) [0|255] "" XXX

"""
  legacy_signals = """ SG_ COUNTER12_1 : 0|12@1+ (1,0) [0|65535] "" XXX
 SG_ TRACK_ID : 16|8@1+ (1,0) [0|255] "" XXX
 SG_ LEAD_VALID_COUNTER : 39|24@0+ (1,0) [0|16777215] "" XXX
 SG_ LONG_DIST_ALT : 71|16@0+ (0.01,0) [0|65535] "m" XXX
 SG_ LAT_DIST_ALT : 80|15@0- (0.01,0) [0|32767] "m" XXX
 SG_ VALID_COUNTER : 159|11@0+ (1,0) [0|2047] "" XXX
 SG_ UNKNOWN : 164|16@0- (1,0) [0|65535] "" XXX
 SG_ LONG_DIST : 194|16@0+ (0.01,0) [0|65535] "m" XXX
 SG_ LAT_DIST : 210|15@0- (0.01,0) [0|32767] "m" XXX
 SG_ COUNTER12_2 : 256|12@1+ (1,0) [0|65535] "" XXX
 SG_ CONFIDENCE : 273|25@0+ (2.98023233e-8,0) [0|33554431] "" XXX
 SG_ ALEAD : 365|13@0- (0.01,0) [0|8191] "ms-2" XXX
 SG_ VLEAD : 368|15@0- (0.01,0) [0|32767] "ms-1" XXX
 SG_ LAT_RELATED : 413|15@0- (0.01,0) [0|32767] "" XXX"""
  seal6_signals = """ SG_ DREL : 50|12@1+ (0.0625,0) [0|255.9375] "m" XXX
 SG_ YREL : 64|10@1- (0.01,0) [-5.12|5.11] "m" XXX
 SG_ AREL : 76|8@1- (0.03125,0) [-4|3.96875] "m/s2" XXX
 SG_ VREL : 96|10@1- (0.03125,0) [-16|15.96875] "m/s" XXX
 SG_ DREL_2 : 186|12@1+ (0.0625,0) [0|255.9375] "m" XXX
 SG_ YREL_2 : 200|10@1- (0.01,0) [-5.12|5.11] "m" XXX
 SG_ AREL_2 : 212|8@1- (0.03125,0) [-4|3.96875] "m/s2" XXX
 SG_ VREL_2 : 232|10@1- (0.03125,0) [-16|15.96875] "m/s" XXX
 SG_ VALID : 309|1@1+ (1,0) [0|1] "" XXX
 SG_ VALID_2 : 371|1@1+ (1,0) [0|1] "" XXX"""
  for i in range(10):
    legacy += f"BO_ {0x280 + i} RADAR_TRACK_{i:02d}: 64 RADAR\n{legacy_signals}\n\n"
  for i in range(16):
    seal6 += f"BO_ {0x670 + i} RADAR_TRACK_{i:02d}: 64 RADAR\n{seal6_signals}\n\n"
  return {"byd_radar_fd.dbc": legacy.rstrip() + "\n", "byd_radar_seal6_fd.dbc": seal6.rstrip() + "\n"}
