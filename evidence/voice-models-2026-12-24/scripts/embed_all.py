"""Векторы голоса одной или нескольких моделей по списку записей (#3999).

embed_all.py <записи.json> <куда> <варианты,через,запятую> <модель> [<модель> ...]
Запись: {"key", "path" от /w (.raw — 16 кГц s16 моно, .wav, .flac), "group", "voice", "phrase", "f0" или "gender"}.
Модель: resemblyzer | ecapa | <имя>.onnx из /w/models.
Варианты: raw — как пришло; vad — как в speaker_id_node (preprocess_wav); vadN — первые N секунд речи после vad.
Образ: voice-assistant плюс pip-пакеты sherpa-onnx, speechbrain. Считать векторы — score_voices.py рядом.
"""

import json
import os
import sys
import time
import wave

import numpy as np

ROOT = "/w"


def load(entry):
    path = os.path.join(ROOT, entry["path"])
    if path.endswith(".raw"):
        signal = np.frombuffer(open(path, "rb").read(), dtype=np.int16).astype(np.float32) / 32768.0
    elif path.endswith(".wav"):
        with wave.open(path, "rb") as handle:
            assert handle.getframerate() == 16000 and handle.getnchannels() == 1
            signal = np.frombuffer(handle.readframes(handle.getnframes()), dtype=np.int16).astype(np.float32) / 32768.0
    else:
        import soundfile

        signal, rate = soundfile.read(path, dtype="float32")
        assert rate == 16000
    skip = int(entry.get("skip", 0) * 16000)
    return signal[skip:]


def make_model(name):
    if name == "resemblyzer":
        from resemblyzer import VoiceEncoder

        encoder = VoiceEncoder(device="cpu", verbose=False)
        return lambda signal: encoder.embed_utterance(signal)
    if name == "ecapa":
        import torch
        from speechbrain.lobes.features import Fbank
        from speechbrain.lobes.models.ECAPA_TDNN import ECAPA_TDNN

        torch.set_num_threads(int(os.environ.get("THREADS", "2")))
        # Числа — из hyperparams.yaml модели: сам yaml на Python 3.14 не читается (hyperpyyaml против ruamel 0.19).
        network = ECAPA_TDNN(
            input_size=80,
            channels=[1024, 1024, 1024, 1024, 3072],
            kernel_sizes=[5, 3, 3, 3, 1],
            dilations=[1, 2, 3, 4, 1],
            attention_channels=128,
            lin_neurons=192,
        )
        state = torch.load("/w/models/ecapa/embedding_model.ckpt", map_location="cpu")
        network.load_state_dict(state)
        network.eval()
        features = Fbank(n_mels=80)

        def run_ecapa(signal):
            with torch.no_grad():
                bank = features(torch.from_numpy(signal)[None, :])
                bank = bank - bank.mean(dim=1, keepdim=True)
                return network(bank).squeeze().numpy()

        return run_ecapa
    import sherpa_onnx

    config = sherpa_onnx.SpeakerEmbeddingExtractorConfig(
        model=os.path.join(ROOT, "models", name), num_threads=int(os.environ.get("THREADS", "2")), provider="cpu"
    )
    extractor = sherpa_onnx.SpeakerEmbeddingExtractor(config)

    def run_onnx(signal):
        stream = extractor.create_stream()
        stream.accept_waveform(sample_rate=16000, waveform=signal)
        stream.input_finished()
        return np.array(extractor.compute(stream), dtype=np.float32)

    return run_onnx


def main():
    entries = json.load(open(sys.argv[1], encoding="utf-8"))
    out_dir = sys.argv[2]
    variants = sys.argv[3].split(",")
    os.makedirs(out_dir, exist_ok=True)
    from resemblyzer import preprocess_wav

    prepared = []
    for entry in entries:
        signal = load(entry)
        speech = preprocess_wav(signal, source_sr=16000)
        prepared.append((entry["key"], signal, speech.astype(np.float32)))
    voiced = {key: len(speech) / 16000.0 for key, _, speech in prepared}
    json.dump(voiced, open(os.path.join(out_dir, "voiced.json"), "w"))
    print("prepared", len(prepared), flush=True)
    for name in sys.argv[4:]:
        model = make_model(name)
        for variant in variants:
            keys, vectors = [], []
            start = time.time()
            seconds = 0.0
            for key, signal, speech in prepared:
                if variant == "raw":
                    piece = signal
                elif variant == "vad":
                    piece = speech
                else:
                    limit = int(float(variant[3:]) * 16000)
                    if len(speech) < limit:
                        continue
                    piece = speech[:limit]
                if len(piece) < 8000:
                    continue
                seconds += len(piece) / 16000.0
                vectors.append(np.asarray(model(np.ascontiguousarray(piece)), dtype=np.float32))
                keys.append(key)
            elapsed = time.time() - start
            target = os.path.join(out_dir, f"{name.replace('.onnx', '')}__{variant}.npz")
            np.savez(target, keys=np.array(keys), vectors=np.stack(vectors))
            print(
                f"{name} {variant}: {len(keys)} записей, размер {vectors[0].shape[0]}, {elapsed:.1f} c, "
                f"{1000 * elapsed / len(keys):.0f} мс на запись, доля от звука {elapsed / seconds:.4f}",
                flush=True,
            )


main()
