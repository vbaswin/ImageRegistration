#pragma once

#include <QStringList>

// Headless batch mode:
//   ImageRegistration.exe --bench cases.json [--out results.json]
//                         [--device auto|cpu|gpu] [--threads N]
// cases.json: {"cases": [{"name": "...", "dicom": "<folder>", "stl": "<file>",
//              "jaw": "upper"|"lower", "series_uid": "" (optional),
//              "series_index": -1 (optional), "stl_as_loaded": false}]}
// Each result holds both transforms (STL -> LPS is the one to compare),
// confidence, scores, timings and the device. tools/bench/compare_bench.py
// compares two result files or a result file and reference poses.
int runBench(const QStringList& args);
