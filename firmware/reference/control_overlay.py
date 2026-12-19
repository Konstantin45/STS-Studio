"""Release-only corrections on top of the pinned ServoProject sources."""


def edit(path, before, after):
    source = path.read_text()
    if source.count(before) != 1:
        raise ValueError(f"Unexpected source in {path.name}: {before[:55]}")
    path.write_text(source.replace(before, after))


def prepare_control(loaded):
    control = loaded / 'Control'
    header = control / 'ComplementaryFilter.h'
    filt = control / 'ComplementaryFilter.cpp'
    core = loaded / 'cpp_core.cpp'
    servo = control / 'DCServo.cpp'

    # Apply signed division to the innovation. Carry discarded sub-Q9 units
    # forward so even one Q9 unit of stationary error eventually closes.
    edit(header, '    long int outFixed;', '''    long int outFixed;
    long int remainder;''')
    edit(filt, '    outFixed = x0 * fixedPoint;', '''    outFixed = x0 * fixedPoint;
    remainder = 0;''')
    edit(filt, '''    outFixed = (aFixed * (outFixed + highFrqDiffFixed) +
            (fixedPoint - aFixed) * lowFrqInFixed) / fixedPoint;''',
         '''    const long predicted = outFixed + highFrqDiffFixed;
    const long error = (fixedPoint - aFixed) * (lowFrqInFixed - predicted) + remainder;
    const long correction = error / fixedPoint;
    outFixed = predicted + correction;
    remainder = error - correction * fixedPoint;''')

    # Check the operations actually performed on the 32-bit target. The wrapped
    # prediction is within [-2^20, 3*2^20), the final correction within +/-2^22.
    edit(core, '''    int64_t left=static_cast<int64_t>(f.aFixed)*(f.outFixed+delta);
    int64_t right=static_cast<int64_t>(f.fixedPoint-f.aFixed)*static_cast<int32_t>(low);
    return left>=INT32_MIN&&left<=INT32_MAX&&right>=INT32_MIN&&right<=INT32_MAX&&
        left+right>=INT32_MIN&&left+right<=INT32_MAX;''',
         '''    int32_t diff, scaled;
    return !__builtin_sub_overflow(static_cast<int32_t>(low), f.outFixed+delta, &diff)
        && !__builtin_mul_overflow(f.fixedPoint-f.aFixed, diff, &scaled)
        && !__builtin_add_overflow(scaled, f.remainder, &scaled);''')

    # L[5] can be below one. Casting it first disabled gain scheduling.
    edit(servo, '''L[4] * (10 * 100 +
                    90 * std::max((int32_t)0, 100 - static_cast<int32_t>(L[5]) * std::abs(static_cast<int32_t>(velRef))))''',
         '''L[4] * (10000.0f -
                    90.0f * std::min(100.0f, L[5] * std::abs(velRef)))''')

    # The board has no verified electrical brake mode. Add viscous feedback
    # only at hold, before limiting and the observer. No change to the PI
    # integrator, trajectory tracking, disabled or open-loop paths.
    edit(servo, '''            controlSignal = adam_std::clamp_cast<int16_t>(L[1] * (vControlRef - x[1]) + Ivel);''',
         '''            const float feedback = velRef == 0.0f ? x[1] * 1.125f : x[1];
            controlSignal = adam_std::clamp_cast<int16_t>(L[1] * (vControlRef - feedback) + Ivel);''')

    # At rest the AS12 can alternate between adjacent calibrated codes on
    # either side of a native target. Stop integrating sub-half-count errors
    # in the outer loop only. Continue tracking the rotor and reporting AS12.
    edit(servo, '''        float backlashCompensationDiff = backlashControlGain * (posRef - rawOutputPos);
        outputPosOffset -= backlashCompensationDiff;''',
         '''        const float outputError = posRef - rawOutputPos;
        if (velRef != 0.0f || std::abs(outputError) >= 0.5f)
            outputPosOffset -= backlashControlGain * outputError;''')
