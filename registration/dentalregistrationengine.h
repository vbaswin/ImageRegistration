#pragma once

#include <memory>

#include "RegistrationTypes.h"

namespace ImageRegistration {

// Entry point of the automatic STL -> CBCT/CT registration
// (AUTO_REGISTRATION_PLAN.md, "Redesign 2026-11-26"):
//
//   DentalSegmentator: a coarse pass over the whole scan finds the chosen
//   jaw's teeth, full-resolution tiles on a box around them label them  ->
//   crown tops (top crownDepthMm along occlusal-up)  ->  the scan's own outer
//   surface there (iso-surface at a level measured on this scan)  ->  STL
//   crowns (classical crop)  ->  FPFH + TEASER++ and arch-frame candidates  ->
//   mutual-support crop  ->  cascaded ICP  ->  residual-based confidence.
//
// The matching (registrationmodel.cpp) uses PCL, TEASER++ and Qt Core, as
// before. One engine keeps the AI sessions and the last AI results of a
// volume, so a second run on the same volume (the other jaw, a re-run) skips
// the coarse pass and only adds missing tiles. Not thread-safe: one
// registration at a time per engine.
class DentalRegistrationEngine {
   public:
    DentalRegistrationEngine();
    ~DentalRegistrationEngine();
    DentalRegistrationEngine(const DentalRegistrationEngine&) = delete;
    DentalRegistrationEngine& operator=(const DentalRegistrationEngine&) = delete;

    RegistrationResult registerStlToImage(const RegistrationInput& input, const RegistrationSettings& settings);

   private:
    struct Impl;
    std::unique_ptr<Impl> m;
};

}  // namespace ImageRegistration
