.syntax unified
.cpu cortex-a5
.thumb
.text

/* Cross-translation-unit CELT operations provide yield points without
 * changing Opus state, arguments (including stack arguments) or results. */
.macro CHECKPOINT name
.global __wrap_\name
.thumb_func
__wrap_\name:
    push {r0-r3,r12,lr}
    bl n31_codec_checkpoint
    pop {r0-r3,r12,lr}
    b __real_\name
.endm
CHECKPOINT clt_mdct_forward_c
CHECKPOINT opus_fft_impl
CHECKPOINT celt_pitch_xcorr_c
CHECKPOINT compute_band_energies
CHECKPOINT alg_quant
CHECKPOINT encode_pulses
CHECKPOINT renormalise_vector
CHECKPOINT comb_filter
CHECKPOINT normalise_bands
CHECKPOINT clt_compute_allocation
CHECKPOINT pitch_downsample
CHECKPOINT pitch_search
CHECKPOINT celt_encode_with_ec
CHECKPOINT celt_preemphasis
CHECKPOINT quant_coarse_energy
CHECKPOINT quant_fine_energy
CHECKPOINT remove_doubling
CHECKPOINT clt_mdct_backward_c
CHECKPOINT alg_unquant
CHECKPOINT decode_pulses
CHECKPOINT unquant_fine_energy
CHECKPOINT unquant_coarse_energy
CHECKPOINT quant_all_bands
