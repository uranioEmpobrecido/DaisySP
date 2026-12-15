#pragma once
#ifndef DSY_PITCHSHIFTER_H
#define DSY_PITCHSHIFTER_H

#include <stdint.h>
#include <cmath>
#ifdef USE_ARM_DSP
#include "arm_math.h"
#endif
#include "Utility/dsp.h"
#include "Utility/delayline.h"
#include "Control/phasor.h"

#ifndef SHIFT_BUFFER_SIZE
#define SHIFT_BUFFER_SIZE 12000
#endif

namespace daisysp
{
// ───────────────── helper PRNG (unchanged)
static inline uint32_t hash_xs32(uint32_t x)
{
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return x;
}
inline uint32_t myrand()
{
    static uint32_t s = 1;
    s                 = hash_xs32(s);
    return s;
}

// ─────────────────────────── PitchShifter
class PitchShifter
{
  public:
    PitchShifter()  = default;
    ~PitchShifter() = default;


    // Nuevo Init con tamaño de buffer en muestras
    void Init(float sr, uint32_t del_size)
    {
        sr_           = sr;
        force_recalc_ = false;
        mod_freq_     = 5.f;

        SetSemitones();

        for(int i = 0; i < 2; ++i)
        {
            gain_[i] = 0.f;
            d_[i].Init();
            phs_[i].Init(sr, 50.f, i ? PI_F : 0.f);
        }

        shift_up_      = true;
        prev_phs_a_    = 0.f;
        prev_phs_b_    = 0.f;
        slewed_mod_[0] = 0.f;
        slewed_mod_[1] = 0.f;
        fun_           = 0.f;
        mod_a_amt_     = 0.f;
        mod_b_amt_     = 0.f;
        mod_coeff_[0]  = 0.f;
        mod_coeff_[1]  = 0.f;
        transpose_     = 0.f;

        // aquí eliges el tamaño útil (clamp al máximo)
        SetDelSize(del_size);
    }

    // compatibilidad si quieres seguir usando el Init antiguo:
    void Init(float sr) { Init(sr, SHIFT_BUFFER_SIZE); }

    // ───────── sample-by-sample processing
    float Process(float& in)
    {
        /* --- two phasors (180° apart) --------------------------- */
        float fade1 = phs_[0].Process();
        float fade2 = phs_[1].Process();

        /* random “flutter” every cycle --------------------------- */
        if(prev_phs_a_ > fade1)
        {
            mod_a_amt_    = fun_ * FastRand() * (del_size_ * 0.5f);
            mod_coeff_[0] = 0.0002f + FastRand() * 0.001f;
        }
        if(prev_phs_b_ > fade2)
        {
            mod_b_amt_    = fun_ * FastRand() * (del_size_ * 0.5f);
            mod_coeff_[1] = 0.0002f + FastRand() * 0.001f;
        }
        prev_phs_a_ = fade1;
        prev_phs_b_ = fade2;

        /* invert phase when shifting **up** ---------------------- */
        if(shift_up_)
        {
            fade1 = 1.f - fade1;
            fade2 = 1.f - fade2;
        }

        mod_[0] = fade1 * (del_size_ - 3);
        mod_[1] = fade2 * (del_size_ - 3);

#ifdef USE_ARM_DSP
        gain_[0] = arm_sin_f32(fade1 * PI_F);
        gain_[1] = arm_sin_f32(fade2 * PI_F);
#else
        gain_[0] = sinf(fade1 * PI_F);
        gain_[1] = sinf(fade2 * PI_F);
#endif

        /* write the input once ----------------------------------- */
        d_[0].Write(in);
        d_[1].Write(in);

        /* smooth random excursion (slew) ------------------------- */
        slewed_mod_[0] += mod_coeff_[0] * (mod_a_amt_ - slewed_mod_[0]);
        slewed_mod_[1] += mod_coeff_[1] * (mod_b_amt_ - slewed_mod_[1]);

        /* set delay for each tap (only once!) -------------------- */
        d_[0].SetDelay(mod_[0] + slewed_mod_[0]);
        d_[1].SetDelay(mod_[1] + slewed_mod_[1]);

        /* read & cross-fade -------------------------------------- */
        float val = d_[0].Read() * gain_[0];
        val += d_[1].Read() * gain_[1];
        return val;
    }

    // ───────── user controls (unchanged except the FIX)
    void SetTransposition(const float& semi)
    {
        if(semi == transpose_ && !force_recalc_)
            return;

        transpose_ = semi;
        shift_up_  = semi >= 0.f;

        float ratio = powf(2.f, fabsf(semi) / 12.f);

        // usa del_size_ actual
        mod_freq_ = (fabsf(ratio - 1.f) * sr_) / del_size_;
        if(mod_freq_ > 200.f)
            mod_freq_ = 200.f;

        phs_[0].SetFreq(mod_freq_);
        phs_[1].SetFreq(mod_freq_);

        force_recalc_ = false;
    }

    void SetDelSize(uint32_t s)
    {
        // s = tamaño que quieres; se clampa al máximo del template
        del_size_     = (s < SHIFT_BUFFER_SIZE) ? s : SHIFT_BUFFER_SIZE;
        force_recalc_ = true;
        SetTransposition(transpose_);
    }

    inline void SetFun(float f) { fun_ = f; }

  private:
    inline void SetSemitones()
    {
        for(size_t i = 0; i < 12; i++)
            semitone_ratios_[i] = powf(2.f, i / 12.f);
    }
    inline float FastRand() { return (myrand() & 0xFFFF) / 65535.f; }

    /* data ------------------------------------------------------- */
    typedef DelayLine<float, SHIFT_BUFFER_SIZE> ShiftDelay;
    ShiftDelay                                  d_[2];

    Phasor   phs_[2];
    float    gain_[2]{}, mod_[2]{};
    float    sr_{48000.f};
    uint32_t del_size_{SHIFT_BUFFER_SIZE};

    float transpose_{0.f};
    float mod_freq_{5.f};

    bool shift_up_{true};
    bool force_recalc_{false};

    /* flutter */
    float fun_{0.f}, mod_a_amt_{0.f}, mod_b_amt_{0.f};
    float slewed_mod_[2]{}, mod_coeff_[2]{};
    float prev_phs_a_{0.f}, prev_phs_b_{0.f};

    float semitone_ratios_[12];
}; // class
} // namespace daisysp
#endif