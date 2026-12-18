"""observe_runner.py - ход одного наблюдения «понаблюдай» (#6158) без ROS: кадры, вырезки, модель, ролик, итог.

Узел (``observe_node``) даёт сюда источники и приёмники:

* ``frame()`` - последний кадр камеры: ``(rgb, (ширина, высота), stamp)`` или ``None``;
* ``observations(stamp)`` - наблюдения детектора рядом с этим кадром (словари ``class_name``, ``bbox``, ``candidate_id``);
* ``describe(jpeg, prompt, schema)`` - визуальная модель (``vision_llm``), ``budget`` - потолок вызовов в час;
* ``archive`` - каталог наблюдения: ролик, мозаики, лучший кадр, итог (:class:`Archive`).

Шаг - :data:`observe.SAMPLE_PERIOD_S`: вырезка по рамке цели и кадр ролика; пачка - мозаика модели, ранний выход на
«да». Итог - словарь для темы результата (:meth:`ObserveRunner.run`).

Модель думает 10-15 с, и всё это время шаги идут: вызов уходит в свой поток (один в полёте), ответ забирается на
ближайшем шаге. Стенд 17.12 21:35Z: пока съёмка стояла на время вызова, перекур сантехника пропал в «слепых» окнах
12-21 и 24-36 с - «нет» вместо «да».
"""

from __future__ import annotations

import json
import os
import shutil
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from . import observe as ob

#: Ролик наблюдения: размер кадра и частота (кадр ролика - каждый шаг вырезки, т. е. 1 к/с × ускорение плеера).
VIDEO_SIZE = (640, 360)
VIDEO_FPS = 5
#: Ротация архива после каждого наблюдения (слово vector2, доска 17.12 19:43Z): старше недели - долой, потом самые
#: старые, пока архив больше 500 МБ (≈250-500 роликов). Отдельного cron нет.
KEEP_DAYS = 7.0
KEEP_BYTES = 500 * 1024 * 1024
#: Отказы до наблюдения (поле ``reason`` итога).
REASON_CAMERA_SILENT = "camera_silent"
REASON_NO_MODEL = "vlm_unavailable"
REASON_BUDGET = "vlm_budget"
REASON_BUSY = "busy"
REASON_PRIVACY = "privacy_mode"
REASON_BAD_REQUEST = "bad_request"

#: Вызов модели в полёте дольше этого - пачка «не видно», наблюдение идёт дальше (поток бросается).
MODEL_WAIT_S = 30.0
#: Хвост после окна (последний вызов и остаток вырезок) - не дольше этого: тул MCP ждёт итог окно + 40 с.
FINISH_SLACK_S = 32.0
#: Опрос ответа модели после окна, когда шагов съёмки уже нет.
POLL_S = 0.2

Frame = Tuple[Any, Tuple[int, int], float]
Describe = Callable[[bytes, str, Dict[str, Any]], str]


def _spawn_daemon(work: Callable[[], None]) -> None:
    threading.Thread(target=work, name="observe-vlm", daemon=True).start()


class _Call:
    """Вызов модели в полёте: пачка ушла (метки плиток, секунда отправки), ответ - когда ``finished``."""

    def __init__(self, marks: List[int], sent_at: float) -> None:
        self.marks = marks
        self.sent_at = sent_at
        self.text = ""
        self.error = ""
        self._done = threading.Event()

    @property
    def finished(self) -> bool:
        return self._done.is_set()

    def answer(self, describe: Describe, mosaic: bytes, prompt: str) -> None:
        try:
            self.text = describe(mosaic, prompt, ob.SCHEMA) or ""
        except Exception as exc:  # noqa: BLE001 - сеть/модель упала: пачка «не видно», наблюдение идёт
            self.error = str(exc) or type(exc).__name__
        finally:
            self._done.set()


class Archive:
    """Каталог одного наблюдения: ``<корень>/<UTC>_<слово>/`` - ролик, мозаики, лучший кадр, итог."""

    def __init__(self, root: str, slug: str, now: float, keep_days: float = KEEP_DAYS,
                 keep_bytes: int = KEEP_BYTES) -> None:
        stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime(now))
        safe = "".join(ch if ch.isalnum() else "_" for ch in slug)[:24] or "scene"
        self.dir = Path(root) / f"{stamp}_{safe}"
        self.dir.mkdir(parents=True, exist_ok=True)
        self._writer: Any = None
        self._prune(Path(root), now, keep_days, keep_bytes)

    def _prune(self, root: Path, now: float, keep_days: float, keep_bytes: int) -> None:
        """Старше ``keep_days`` - долой; потом самые старые, пока архив больше ``keep_bytes``. Своё - не трогаем."""
        runs = sorted((p for p in root.iterdir() if p.is_dir() and p != self.dir), key=lambda p: p.name)
        sizes = {p: _size(p) for p in runs}
        total = sum(sizes.values())
        for old in runs:
            too_old = now - old.stat().st_mtime > keep_days * 86400.0
            if not too_old and total <= keep_bytes:
                continue
            shutil.rmtree(old, ignore_errors=True)
            total -= sizes[old]

    def video_frame(self, rgb: Any) -> None:
        """Кадр в ролик (cv2 лениво; без него ролика нет, наблюдение идёт)."""
        try:
            import cv2  # noqa: PLC0415

            if self._writer is None:
                fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                self._writer = cv2.VideoWriter(str(self.dir / "video.mp4"), fourcc, VIDEO_FPS, VIDEO_SIZE)
            self._writer.write(cv2.cvtColor(cv2.resize(rgb, VIDEO_SIZE), cv2.COLOR_RGB2BGR))
        except Exception:  # noqa: BLE001 - ролик вторичен, наблюдение важнее
            self._writer = False

    def save(self, name: str, data: bytes) -> str:
        path = self.dir / name
        path.write_bytes(data)
        return str(path)

    def close(self, result: Dict[str, Any]) -> None:
        if self._writer:
            self._writer.release()
            self._writer = None
        (self.dir / "result.json").write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")

    @property
    def video(self) -> Optional[str]:
        if self._writer:
            self._writer.release()
            self._writer = None
        path = self.dir / "video.mp4"
        return str(path) if path.exists() and path.stat().st_size > 0 else None


def _decisive(run: ob.Observation) -> int:
    """Номер решающей пачки: первая «да», иначе последняя; пачек нет - -1."""
    for verdict in run.verdicts:
        if verdict.answer == ob.ANSWER_YES:
            return verdict.batch
    return run.verdicts[-1].batch if run.verdicts else -1


class ObserveRunner:
    """Одно наблюдение: шаги по часам, пачки для модели, итог."""

    def __init__(
        self,
        frame: Callable[[], Optional[Frame]],
        observations: Callable[[float], Sequence[Dict[str, Any]]],
        describe: Optional[Describe],
        budget: Any,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
        wall: Callable[[], float] = time.time,
        log: Callable[[str], None] = print,
        spawn: Callable[[Callable[[], None]], None] = _spawn_daemon,
    ) -> None:
        self._frame = frame
        self._observations = observations
        self._describe = describe
        self._budget = budget
        self._clock = clock
        self._sleep = sleep
        self._wall = wall
        self._log = log
        self._spawn = spawn

    def run(self, request: Dict[str, Any], archive: Optional[Archive]) -> Dict[str, Any]:
        """Наблюдать по запросу ``{question, ids, seconds}``; итог - словарь для темы результата."""
        question = str(request.get("question") or "").strip()
        if not question:
            return {"ok": False, "reason": REASON_BAD_REQUEST}
        if self._describe is None:
            return {"ok": False, "reason": REASON_NO_MODEL}
        if self._frame() is None:
            return {"ok": False, "reason": REASON_CAMERA_SILENT}
        run = ob.Observation(question, seconds=ob.clamp_seconds(request.get("seconds")))
        ids = [str(i) for i in request.get("ids") or [] if i]
        best: Dict[int, bytes] = {}
        refusal = self._loop(run, ids, archive, best)
        result = {"ok": refusal is None, "reason": refusal or "", **run.result(), "decisive_batch": _decisive(run)}
        self._attach_files(result, archive, best)
        return result

    def _loop(self, run: ob.Observation, ids: List[str], archive: Optional[Archive],
              best: Dict[int, bytes]) -> Optional[str]:
        started = self._clock()
        deadline = run.seconds + FINISH_SLACK_S
        call: Optional[_Call] = None
        while True:
            now = self._clock() - started
            self._step(run, ids, archive, best, now)
            call = self._collect(run, call, now)
            if call is None and not run.done(now) and run.batch_due(now):
                refusal, call = self._send(run, archive, now)
                if refusal is not None:
                    return refusal
                call = self._collect(run, call, now)
            if call is None and run.done(now):
                return None
            if now >= deadline:
                self._log(f"#6158 хвост после окна вышел ({FINISH_SLACK_S:.0f} с): ответ и остаток не ждём")
                return None
            period = ob.SAMPLE_PERIOD_S if now < run.seconds else POLL_S
            self._sleep(max(0.0, period - ((self._clock() - started) - now)))

    def _step(self, run: ob.Observation, ids: List[str], archive: Optional[Archive], best: Dict[int, bytes],
              now: float) -> None:
        if now >= run.seconds:
            return
        frame = self._frame()
        if frame is None:
            return
        rgb, size, stamp = frame
        observations = self._observations(stamp)
        kind, box = ob.choose_target(observations, ids)
        rect = ob.crop_rect(box, size, kind) if box is not None else None
        crop = ob.encode_crop(rgb, rect)
        if crop is None:
            return
        face_id = ob.face_of_target(observations, box) if rect is not None else ""
        run.add(ob.Sample(t=now, jpeg=crop, kind=kind if rect is not None else ob.KIND_FRAME, face_id=face_id))
        best[int(round(now))] = crop
        if archive is not None:
            archive.video_frame(rgb)

    def _send(self, run: ob.Observation, archive: Optional[Archive],
              now: float) -> Tuple[Optional[str], Optional[_Call]]:
        """Пачка - модели в своём потоке; отказ бюджета - причина, мозаики нет - ничего не ушло."""
        batch = run.take_batch(now)
        marks = ob.labels(batch)
        mosaic = ob.build_mosaic(batch)
        if mosaic is None:
            return None, None
        if archive is not None:
            archive.save(f"mosaic_{len(run.verdicts)}.jpg", mosaic)
        if not self._budget.try_acquire(self._wall()):
            return REASON_BUDGET, None
        call = _Call(marks, now)
        prompt = ob.prompt(run.question, marks)
        describe = self._describe
        self._spawn(lambda: call.answer(describe, mosaic, prompt))
        return None, call

    def _collect(self, run: ob.Observation, call: Optional[_Call], now: float) -> Optional[_Call]:
        """Ответ пришёл - вердикт пачки; молчит дольше :data:`MODEL_WAIT_S` - пачка «не видно»; иначе ждём дальше."""
        if call is None:
            return None
        if not call.finished:
            if now - call.sent_at < MODEL_WAIT_S:
                return call
            self._log(f"#6158 модель молчит {MODEL_WAIT_S:.0f} с - пачка «не видно»")
            text = ""
        else:
            text = call.text
            if call.error:
                self._log(f"#6158 модель не ответила: {call.error}")
        verdict = ob.parse_verdict(text, call.marks, len(run.verdicts))
        self._log(f"#6158 пачка {verdict.batch}: {verdict.answer} {verdict.frame_t} «{verdict.evidence}» "
                  f"(думала {now - call.sent_at:.0f} с)")
        run.record(verdict)
        return None

    @staticmethod
    def _attach_files(result: Dict[str, Any], archive: Optional[Archive], best: Dict[int, bytes]) -> None:
        if archive is None:
            return
        at = result.get("at_s")
        key = int(round(at)) if at is not None else (max(best) if best else None)
        if key is not None and key in best:
            result["best_jpeg"] = archive.save("best.jpg", best[key])
        result["id"] = archive.dir.name
        mosaic = archive.dir / f"mosaic_{result.get('decisive_batch', -1)}.jpg"
        result["mosaic"] = str(mosaic) if mosaic.exists() else None
        result["video"] = archive.video
        result["dir"] = str(archive.dir)
        archive.close(result)


#: Выдача ролика и мозаики по id наблюдения (сервис ``/perception/observe/clip``, слово vector2 17.12 20:13Z).
CLIP_VIDEO = 0
CLIP_MOSAIC = 1
REASON_NO_CLIP = "no_clip"
REASON_BAD_ID = "bad_id"


def _clip_folder(root: str, observation_id: str) -> Optional[Path]:
    """Папка наблюдения по id: только имя внутри архива и с итогом; иначе ``None``."""
    name = (observation_id or "").strip()
    if not name or "/" in name or "\\" in name or name.startswith("."):
        return None
    folder = Path(root) / name
    return folder if (folder / "result.json").is_file() else None


def _clip_file(folder: Path, result: Dict[str, Any], op: int) -> Optional[Tuple[str, Path]]:
    """``(вид, файл)``: ролик по ``op=0``, если он есть, иначе решающая мозаика; ничего - ``None``."""
    video = folder / "video.mp4"
    if op == CLIP_VIDEO and video.is_file() and video.stat().st_size > 0:
        return "video", video
    mosaic = folder / Path(str(result.get("mosaic") or "")).name if result.get("mosaic") else None
    if mosaic is not None and mosaic.is_file():
        return "mosaic", mosaic
    return None


def clip_reply(root: str, observation_id: str, op: int) -> Tuple[bool, str, Dict[str, Any], bytes]:
    """``(ok, причина, данные, байты)`` по id наблюдения: ``op=0`` - ролик (нет - мозаика), ``op=1`` - мозаика."""
    folder = _clip_folder(root, observation_id)
    if folder is None:
        return False, REASON_BAD_ID, {}, b""
    result = json.loads((folder / "result.json").read_text(encoding="utf-8"))
    found = _clip_file(folder, result, op)
    if found is None:
        return False, REASON_NO_CLIP, {}, b""
    kind, path = found
    data = path.read_bytes()
    info = {key: result.get(key) for key in ("question", "answer", "evidence", "at_s")}
    return True, "", {"kind": kind, "bytes": len(data), "id": folder.name, **info}, data


def _size(path: Path) -> int:
    return sum(f.stat().st_size for f in path.rglob("*") if f.is_file())


def observations_root(env: Optional[Dict[str, str]] = None) -> str:
    """Корень архива наблюдений: ``OBSERVE_DIR`` или ``/data/observations``."""
    env = os.environ if env is None else env
    return (env.get("OBSERVE_DIR") or "").strip() or "/data/observations"
