// gusli.scd — гусли звончатые: щипок по проволочной струне и звон над доской
//
// Струна — как в balalaika.scd (там же — почему не Pluck и откуда числа), но проволочная: гармоники чуть выше ровных,
// звенит вдвое дольше. Концом доли нота не глушится, как на гуслях, но и не висит вечно: на быстрых нотах звон прошлых
// сливался в синтезатор.
SynthDef.new(\gusli, {
        |amp=1, sus=1, pan=0, freq=0, fmod=0, bus=0, blur=1|
        var pitch, pick, base, sig, body, hold;
        sus = sus * blur;
        pitch = (In.kr(bus, 1) + fmod).clip(50, 3500);
        pick = Impulse.ar(0);
        base = (pitch / 262).pow(0.68) * 1.36;
        sig = Mix([[1, 1], [1.0052, 0.71]].collect({ |string|
            Mix((1..16).collect({ |number|
                var tone, loss, level;
                tone = pitch * string[0] * number * (1 + (0.0006 * number.squared)).sqrt;
                level = (number * 0.623).sin.abs * number.pow(-0.41);
                loss = base + (0.0022 * (tone / 1000).squared * pitch);
                Ringz.ar(pick, tone.min(7000), 6.91 / loss) * level * string[1] * (tone < 7000)
            }))
        }));
        // палец по струне и доска
        sig = sig + (WhiteNoise.ar(0.66) * Decay.ar(pick, 0.017));
        body = Mix(BPF.ar(sig, [278, 641, 3284], 0.9, [0.31, 0.31, 0.37]));
        sig = LeakDC.ar(sig + body);
        hold = (sus * 2.5).clip(0.38, 4.0);
        sig = sig * EnvGen.ar(Env([1, 1, 0], [hold * 0.6, hold * 0.4], [0, -3]));
        ReplaceOut.ar(bus, Pan2.ar(sig * amp * 0.15 * (pitch / 440).pow(0.5), pan))
}).add;
