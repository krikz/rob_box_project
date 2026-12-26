// musiclevels.scd — измеритель музыки для эквалайзера на лице робота (#3780)
//
// Ничего не играет: слушает мастер-шину после masterfilter и пишет на шины управления громкость восьми полос, от баса к
// верхам. Читает их engine/music_levels.py и отдаёт лицу темой /voice/music/levels. Номер шины, число полос и имя синта
// повторены там же, сверяет test_music_levels_3780.py.
//
// Узел 998 ставит и снимает сам music_levels.py: он нужен, только пока играет музыка. Место — хвост RootNode, за 999.
//
// Полосы — до среза мастер-шины: на роботе scsynth идёт на 16 кГц, и выше ~4,4 кГц masterfilter ничего не пропускает.
// Огибающая: атака 10 мс — бочка видна сразу; спад 180 мс — столбик опускается, а не мигает (кадр раз в 64 мс).
// Цена на Sound Pi — 25 блоков, 0,06 % процессора scsynth (замер 26.12.2026).

SynthDef.new(\musiclevels, {
    |bus = 0, levelBus = 4000, attack = 0.01, release = 0.18|
    var sig, bands;
    sig = Mix(In.ar(bus, 2)) * 0.5;
    // NaN/Inf не должен защёлкнуться в огибающих: столбики замерли бы до перезапуска (правило 1 masterfilter.scd).
    sig = Select.ar(CheckBadValues.ar(sig, 0, 0).min(1), [sig, DC.ar(0)]);
    bands = [60, 120, 240, 480, 900, 1600, 2600, 4000].collect({ |freq|
        Amplitude.kr(BPF.ar(sig, freq, 0.9), attack, release)
    });
    Out.kr(levelBus, bands);
}).add;
