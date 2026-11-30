
/* dres: should the depth (Hi-Z) buffer follow the render resolution, and how
   wide must its hysteresis be when the render resolution is dynamic?

   One frame, in seconds:
       total = fixed + content + (k_build + k_query) * texels

     fixed     passes that neither change with depth texels nor with how many
               objects survive the cull (UI, post, audio, logic)
     content   per surviving object: draw, shadow, material setup -- this is
               what the cull is actually buying
     depth     the Hi-Z work itself

   The colour targets are not in this budget on purpose.  Render resolution
   times every pass, so it cannot decide a depth-only question; that belongs to
   the dynamic-resolution controller.  This decision is local to the frame.

   Symbols
     a     = texels_lo / texels_hi        texel area ratio (4/9 for 720p)
     q_hi,
     q_lo                                 reject fraction at the two depths
     loss  = (q_hi - q_lo) / (1 - q_hi)   content time added by the loss

   loss is relative to what was *drawn*, not to all candidates: 60% -> 55%
   moves survivors from 40% to 45% of candidates, a 12.5% raise in content
   time, not 5%.  That ratio is small enough to be missed by an eye test and
   large enough to flip the decision on cheap hardware.                        */
#include <stdio.h>
#include <math.h>

typedef struct {
    double texels;
    double k_build;     /* s per texel */
    double k_query;     /* s per texel */
    double content;     /* s: per-survivor work at this resolution */
    double fixed;       /* s: passes untouched by this decision */
} Frame;

static double frame_total(const Frame* f) {
    return f->fixed + f->content + (f->k_build + f->k_query) * f->texels;
}

static double depth_share(const Frame* f) {
    double t = frame_total(f);
    return t > 0.0 ? (f->k_build + f->k_query) * f->texels / t : -1.0;
}

static double content_share(const Frame* f) {
    double t = frame_total(f);
    return t > 0.0 ? f->content / t : -1.0;
}

static double area_ratio(double lo, double hi) {
    return (lo > 0.0 && hi > 0.0) ? lo / hi : -1.0;
}

static double draw_loss(double q_hi, double q_lo) {
    if (q_hi < 0.0 || q_hi >= 1.0) return -1.0;
    double d = q_hi - q_lo;
    return d > 0.0 ? d / (1.0 - q_hi) : 0.0;
}

/* --- rejection as a function of texel area -------------------------------

   Let a texel be "background" for an object when its stored sample would not
   make the object visible.  The query is visible as soon as *any* texel in
   its T x T footprint is background, so
       q(A) = q_hi ^ (A ^ eta),        A = 1 / a = T^2
   eta is the scene's depth-structure exponent:
       eta -> 1  texels are independent noise     (largest loss)
       eta -> 0  the depth is one flat surface    (no loss at all)
   Two rejection measurements at two resolutions fit eta once; after that the
   loss at any other resolution is a prediction, not a measurement.            */
static double reject_at_area(double q_hi, double a, double eta) {
    if (q_hi <= 0.0 || q_hi >= 1.0 || a <= 0.0 || a > 1.0 || eta < 0.0) return -1.0;
    return pow(q_hi, pow(1.0 / a, eta));
}

static double fit_eta(double q_hi, double q_lo, double a) {
    if (q_hi <= 0.0 || q_hi >= 1.0 || q_lo <= 0.0 || q_lo >= 1.0) return -1.0;
    if (a <= 0.0 || a >= 1.0) return -1.0;
    return log(log(q_lo) / log(q_hi)) / log(1.0 / a);
}

static double draw_loss_model(double q_hi, double a, double eta) {
    return draw_loss(q_hi, reject_at_area(q_hi, a, eta));
}

/* --- the switch -----------------------------------------------------------

   Following the render resolution down is worth it iff the depth time saved
       (k_b + k_q)(texels_hi - texels_lo)
   beats the content time added
       content * loss.
   Divide through by the frame total:
       depth_share / content_share > loss,
   i.e. one device number, cull : content, against one scene number, loss.
   "Build time" alone is meaningless -- 60 us of Hi-Z is 0.4% of a frame or
   8% of one, and only the second is a lever.                                  */
static double break_even_ratio(double q_hi, double q_lo) {
    return draw_loss(q_hi, q_lo);
}

static double device_ratio(const Frame* f_hi) {
    double cs = content_share(f_hi);
    return cs > 0.0 ? depth_share(f_hi) / cs : -1.0;
}

static int follow_depth_res(double q_hi, double q_lo, const Frame* f_hi) {
    double r = device_ratio(f_hi);
    return (r >= 0.0 && r > break_even_ratio(q_hi, q_lo)) ? 1 : 0;
}

/* --- hysteresis width -----------------------------------------------------

   The quantity to control is not the cull rate variance directly but the
   draw-time variance it causes, since that is what shows up as pacing.  Two
   bounds, in resolution levels and in frames:

   width >= the flag's own deadband
       if the depth level follows the flag's deadband, no flag that the
       controller would itself reverse can move the depth map.  This is a
       quantisation argument and holds without measuring anything.

   hold <= S / |dC|
       dC is the per-frame cost of sitting one level wrong (build saved or
       content added), S is one rebuild.  Delaying H frames only pays if the
       flag returns within H, and then at most S/|dC| frames of waiting are
       break-even.  If the cap is shorter than one DRS dwell, temporal
       hysteresis cannot be justified at all -- rebuild instead.  For a Hi-Z
       pyramid (S ~ 60 us) the cap is well under a frame, so the answer is
       "quantise, do not hold".                                                */
static double hyst_width_levels(double flag_deadband_levels) {
    return flag_deadband_levels > 0.0 ? flag_deadband_levels : -1.0;
}

static double hyst_max_hold_frames(double rebuild_s, double delta_per_frame_s) {
    if (delta_per_frame_s <= 1e-15) return -1.0;
    return rebuild_s / delta_per_frame_s;
}

/* 1 = a temporal hold of `dwell_frames` is affordable, 0 = rebuild every flip */
static int hysteresis_justified(double dwell_frames, double rebuild_s,
                                double delta_per_frame_s) {
    double cap = hyst_max_hold_frames(rebuild_s, delta_per_frame_s);
    return (cap >= 0.0 && dwell_frames <= cap) ? 1 : 0;
}

/* which depth level to use, on a coarse grid so noise under one DRS step
   cannot move it: round the render level down toward finer, so the depth map
   is never coarser than the frame it describes.  The cost of the extra
   fineness is bounded by one grid step of build per frame; the benefit is
   that no flag inside one deadband ever changes the cull result. */
static int depth_level_for_render(int render_level, int gridstep) {
    if (render_level < 0 || gridstep < 1) return -1;
    return (render_level / gridstep) * gridstep;
}

/* ---- test harness ------------------------------------------------------- */

static int failures = 0;
static void check(const char* name, int ok) {
    printf("%s=%d\n", name, ok ? 1 : 0);
    if (!ok) failures++;
}

int main(void) {
    double a = area_ratio(1280.0 * 720.0, 1920.0 * 1080.0);
    check("area_ratio_720_over_1080", fabs(a - 4.0 / 9.0) < 1e-12);

    /* the reported drop: 60% -> 55% is a 12.5% content increase */
    double loss = draw_loss(0.60, 0.55);
    check("loss_relative_to_drawn", fabs(loss - 0.125) < 1e-12);
    check("loss_exceeds_probability_drop", loss > 0.05);

    /* fit the depth-structure exponent to the one measured pair */
    double eta = fit_eta(0.60, 0.55, a);
    check("eta_in_unit_interval", eta > 0.0 && eta < 1.0);
    check("model_reproduces_fit", fabs(draw_loss_model(0.60, a, eta) - loss) < 1e-12);
    /* predict a further step down, 720p -> 540p, without re-measuring */
    double a540 = 960.0 * 540.0 / (1280.0 * 720.0);
    double loss540 = draw_loss_model(0.55, a540, eta);
    check("predicted_extra_step", loss540 > 0.0 && isfinite(loss540));

    /* break-even is the scene constant only */
    check("break_even_is_loss", fabs(break_even_ratio(0.60, 0.55) - 0.125) < 1e-12);

    /* low-end phone: cull 4% of frame, content 36% -> 0.111 < 0.125, keep */
    Frame low = { 1920.0 * 1080.0, 3.0e-10, 2.2e-11, 0.0060, 0.0100 };
    check("low_end_ratio", fabs(device_ratio(&low) - 0.1111) < 1e-3);
    check("low_end_keeps_hi", follow_depth_res(0.60, 0.55, &low) == 0);

    /* PC: cull 9%, content 18% -> 0.5 > 0.125, follow */
    Frame pc = { 1920.0 * 1080.0, 6.5e-10, 7.3e-11, 0.0030, 0.0122 };
    check("pc_ratio", fabs(device_ratio(&pc) - 0.5) < 1e-3);
    check("pc_follows_lo", follow_depth_res(0.60, 0.55, &pc) == 1);

    /* same device, a scene whose depth structure is much noisier (loss 0.5):
       0.5 > 0.5 is false, so the same hardware flips to keeping the hi-res
       depth map.  The device did not change; the scene did. */
    check("same_device_noisy_scene_keeps_hi", follow_depth_res(0.60, 0.40, &pc) == 0);

    /* where the switch actually flips for this device and scene: the depth
       share that exactly equals the loss-borne content share */
    double flip = break_even_ratio(0.60, 0.55) * content_share(&pc);
    check("flip_point_is_loss_share", fabs(flip - 0.125 * content_share(&pc)) < 1e-12);

    /* ---- hysteresis ------------------------------------------------------ */
    /* depth grid steps two render levels: any flag inside one step holds */
    check("grid_snaps_down_even", depth_level_for_render(2, 2) == 2);
    check("grid_snaps_down_odd", depth_level_for_render(3, 2) == 2);
    check("grid_no_negative", depth_level_for_render(-1, 2) == -1);

    /* Hi-Z rebuild ~60 us, sitting one level wrong costs 40 us/frame ->
       the hold cap is 1.5 frames, so a temporal hold cannot be justified */
    double cap = hyst_max_hold_frames(60e-6, 40e-6);
    check("hiz_cap_under_two_frames", cap > 1.0 && cap < 2.0);
    check("hiz_hold_not_justified", hysteresis_justified(8.0, 60e-6, 40e-6) == 0);

    /* a full rebuild that costs most of a frame does justify waiting */
    check("heavy_hold_justified", hysteresis_justified(3.0, 8e-3, 0.5e-3) == 1);

    /* the width is in levels, and equals the flag's deadband by construction */
    check("width_tracks_deadband", fabs(hyst_width_levels(1.0) - 1.0) < 1e-12);
    check("width_rejects_zero", hyst_width_levels(0.0) < 0.0);

    printf("all_ok=%d\n", failures == 0);
    return failures == 0 ? 0 : 1;
}
