#pragma once

// The CBCT half of the matching (AUTO_REGISTRATION_PLAN.md, "Redesign
// 2026-11-26", steps 3-5, and "Segmented inputs"):
//   1. the chosen jaw's teeth from the DentalSegmentator labels on the AI box:
//      its own label when both jaws are in the scan, both tooth labels when
//      only one is (a segmented Mandible/Maxilla export, a crop);
//   2. their crown tops - tooth voxels within crownDepthMm of the local top
//      along the normal of the plane through their cusp tips;
//   3. the scan's own outer surface on those crown tops: the iso-surface at a
//      level measured on this scan, halfway between the crown tops and the
//      tissue just outside them. No fixed HU anywhere.

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include <cstdint>
#include <string>
#include <vector>

#include "RegistrationTypes.h"
#include "dentalsegmenter.h"
#include "regmath.h"

namespace ImageRegistration {

class CbctVolume;

// Which AI labels make up the chosen jaw.
struct CrownLabels {
    int ownTeeth = 4;
    int otherTeeth = 3;
    int ownBone = 2;
    // Gums -> crowns before measuring: +S for the lower jaw, -S for the upper.
    rm::V3 upPrior{0.0, 0.0, 1.0};
    std::string jawName = "lower";
    std::string otherJawName = "upper";
};

struct AiCrowns {
    bool ok = false;
    std::string error;
    std::vector<std::string> notes;

    // Every AI label on the box at full resolution: volume (mm3) and mean
    // height (LPS S). Filled before any failure, for the engine's checks.
    double labelMm3[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    double labelS[8] = {0, 0, 0, 0, 0, 0, 0, 0};

    // One jaw or two in the crown tiles (CrownTopParams): with one jaw, both
    // tooth labels are the chosen jaw's teeth. bandOffsetMm: median height of
    // the all-teeth crown band minus that of the own label's band (NaN when
    // the own label has no band); boneShare: share of the all-teeth band's top
    // with AI bone 1-2 mm beyond it.
    bool oneJaw = false;
    double bandOffsetMm = 0.0;
    double boneShare = 0.0;
    // A one-jaw scan whose teeth point away from the chosen jaw's crown side:
    // it holds the other jaw (the error says so; no retry helps).
    bool wrongJaw = false;

    double teethMm3 = 0.0;        // the chosen teeth after the island clean-up
    double crownTopMm3 = 0.0;
    // Gums -> crowns, unit, LPS: the normal of the plane through the teeth's
    // top points (cusp tips, incisal edges), as the STL is levelled.
    rm::V3 upLps{0.0, 0.0, 1.0};
    double upFromPriorDeg = 0.0;     // from the patient axis
    double rootsFromPriorDeg = 0.0;  // roots-to-crowns (any bone) from the patient axis; NaN if unknown
    // Crown-top voxels on the box faces -x, +x, -y, +y, -z, +z (canonical):
    // the box should grow there.
    bool touches[6] = {false, false, false, false, false, false};

    // Medians of the stored values of the crown tops (>= 0.8 mm inside their
    // surface) and of the tissue 0.8-1.6 mm outside it; the outer surface is
    // at their midpoint.
    double insideValue = 0.0, outsideValue = 0.0, level = 0.0;

    // Crown-top surface voxels (LPS), for the diagnostics.
    std::vector<rm::V3> shellLps;
    rm::V3 bbMin, bbMax;  // LPS bounds of the crown top

    // True when an outer-surface point (LPS) lies on these crown tops: within
    // shellMm of their surface, nearer to it than to the other jaw's teeth,
    // and at most depthMaxMm below the local top (the STL trim's rule).
    bool onCrownTop(const rm::V3& lps) const;

    // Lookup tables on the AI box (canonical grid).
    int lo[3] = {0, 0, 0}, n[3] = {0, 0, 0};
    rm::Affine lpsToCanon;
    double shellMm = 1.0;
    std::vector<float> dShell2;  // mm^2 to the crown-top surface
    std::vector<float> dOther2;  // mm^2 to the other jaw's teeth; empty = none
    // Occlusal frame and local-top heights, for the exact depth check.
    rm::V3 frameOrigin, frameE1, frameE2;
    double envU0 = 0.0, envV0 = 0.0, envCell = 0.5;
    int envNu = 0, envNv = 0;
    std::vector<float> envelope;
    double depthMaxMm = 5.0;
};

AiCrowns buildAiCrowns(const CbctVolume& vol, const CanonicalGrid& grid, const BoxLogits& box, const ModelInfo& mi,
                       const CrownLabels& labels, const CrownTopParams& params);

// The CBCT iso-surface at crowns.level around the crown tops, as points in
// LPS (one vertex cell each), keeping only the points on the crown tops.
// `note` receives one line for the summary.
vtkSmartPointer<vtkPolyData> extractCrownSurface(const CbctVolume& vol, const AiCrowns& crowns, std::string* note);

}  // namespace ImageRegistration
