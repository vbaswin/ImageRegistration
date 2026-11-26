#pragma once

#include <vtkPolyData.h>
#include <vtkSmartPointer.h>

#include <string>

#include "RegistrationTypes.h"

namespace ImageRegistration {

// Classical (no learning) extraction of the tooth crowns from a dental STL -
// the STL-side counterpart of the CBCT tooth labels.
//
//   1. Clean-up. Pieces that are not anatomy are dropped (debris, flat plates
//      exported with the model) and exactly flat regions (model bases,
//      trimming flaps) are set aside as background.
//   2. Levelling. The rough part of the surface is the teeth and STL triangles
//      face outward, so the side the rough faces look towards is occlusal.
//      That needs no open mesh boundary, which is what lets a closed model
//      with a base level correctly. The tilt is then refined to the robust
//      plane through the cusp tips.
//   3. Segmentation. A random walk on the mesh from tooth seeds (cusp tips and
//      the occlusal envelope) and gum seeds (deep below the occlusal surface,
//      far from every tip, the scan's free edge, flat regions), with edge
//      weights that collapse across concave creases. The gingival margin is
//      such a crease, so that is where the two labels meet.
//
// Prototyped and checked on 20 arches in tools/stl_crown_analysis/classical.py
// (STL_CROWN_EXTRACTION_NOTES.md sections 7-8); this is a port of it.
class StlCrownSegmenter {
   public:
    struct Result {
        // Crown surface in the STL's own frame. Null unless the segmentation
        // ran; check `plausible` before trusting it.
        vtkSmartPointer<vtkPolyData> crowns;

        // Unit vector from the gums toward the cusps, in the STL's own frame.
        // Meaningful only when `levelled` is true.
        double occlusalUpWorld[3] = {0.0, 0.0, 0.0};

        bool levelled = false;    // a valid occlusal plane was found
        bool plausible = false;   // levelled, and the crowns pass the area gate

        bool closedMesh = false;
        bool windingReversed = false;  // triangles were wound inward
        std::string axisSource;        // which axis candidate won
        int cuspTips = 0;              // coplanar tips that define the plane
        double tipSpreadMm = 0.0;      // minor spread of those tips
        int droppedPieces = 0;         // junk pieces removed
        double flatAreaMm2 = 0.0;      // flat regions set aside
        double crownAreaMm2 = 0.0;
        // Share of the rough (tooth) surface facing away from occlusal-up. One
        // arch faces up; an STL holding both arches in occlusion faces both
        // ways. Measured after the levelling, so `segment = false` has it too.
        double downFacingShare = 0.0;
        bool bothArches = false;
        int inputPoints = 0;
        int crownPoints = 0;
        int solverIterations = 0;
        double seconds = 0.0;

        // One line for the log and the result message.
        std::string summary;
    };

    // `segment = false` stops after the clean-up and the levelling: what the
    // Off crop mode needs, which uses the STL as loaded but still wants its
    // occlusal axis.
    static Result run(vtkPolyData* stl,
                      const RegistrationSettings::CrownCrop::Classical& params,
                      bool segment = true);
};

}  // namespace ImageRegistration
