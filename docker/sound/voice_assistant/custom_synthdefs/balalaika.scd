// balalaika.scd — балалайка-прима: пара струн, сухой яркий щипок у подставки, на долгой ноте тремоло пальцем
//
// Струна — резонаторы Ringz на её гармониках: удар длится один отсчёт, дальше каждая гармоника гаснет сама, верхние
// быстрее. Линия задержки (Pluck) здесь не годится: на 16 кГц верх у неё гаснет не как у струны, а как период лёг на
// сетку отсчётов. Числа (место щипка, спад, потери, расстройка пары, корпус) подобраны перебором в пределах настоящей
// струны, судья — распознаватель звуков YAMNet: scripts/music/loudness_nrt_v2.md, «Народные инструменты».
//
// Нота длиннее половины секунды играется тремоло: первый удар сильнее, удар вверх слабее удара вниз, рука не метроном.
// Конец ноты палец гасит.
SynthDef.new(\balalaika, {
        |amp=1, sus=1, pan=0, freq=0, fmod=0, bus=0, blur=1|
        var pitch, strokes, down, first, pick, base, sig, body;
        sus = sus * blur;
        pitch = (In.kr(bus, 1) + fmod).clip(60, 3500);
        strokes = Impulse.ar((sus > 0.5) * LFNoise1.ar(4).range(11.6, 13.6)) * (Line.ar(0, 1, sus.max(0.02)) < 0.93);
        down = ToggleFF.ar(strokes);
        first = EnvGen.ar(Env([1, 0], [0.05]));
        pick = strokes * (0.42 + (down * 0.2) + (first * 0.38)) * WhiteNoise.ar(0.1, 1);
        base = (pitch / 262).pow(0.5) * 3.07;
        sig = Mix([[1, 1], [1.005, 0.48]].collect({ |string|
            Mix((1..16).collect({ |number|
                var tone, loss, level;
                tone = pitch * string[0] * number;
                level = (number * 0.636).sin.abs * number.pow(-0.77);
                loss = base + (0.0014 * (tone / 1000).squared * pitch);
                Ringz.ar(pick, tone.min(7000), 6.91 / loss) * level * string[1] * (tone < 7000)
            }))
        }));
        // ноготь по струне и стук корпуса
        sig = sig + (WhiteNoise.ar(0.085) * Decay.ar(pick, 0.02)) + (Ringz.ar(pick, 467, 0.138) * 0.39);
        body = Mix(BPF.ar(sig, [467, 1056, 4200], 0.58, [0.47, 0.47, 0.57]));
        sig = LeakDC.ar(sig + body);
        sig = sig * EnvGen.ar(Env([1, 1, 0], [sus.max(0.12), 0.14], [0, -6]));
        ReplaceOut.ar(bus, Pan2.ar(sig * amp * 0.25 * (pitch / 440).pow(0.35), pan))
}).add;
