// Очередь снимков экрана «ЛИЦА» (#6119): страница на экране — первой, после разрыва счёт «в полёте» заново.

import { describe, expect, it } from "vitest";
import { FACE_PHOTOS_IN_FLIGHT, FacePhotoQueue, transientPhotoFailure } from "../src/state/face_photo_queue";

function page(n: number): string[] {
  return Array.from({ length: 6 }, (_, i) => `p${n}c${i}`);
}

describe("FacePhotoQueue", () => {
  it("не больше трёх в полёте; ответ освобождает место; не ушло — «нет снимка» сразу", () => {
    const queue = new FacePhotoQueue();
    const sent: string[] = [];
    const failed: string[] = [];
    queue.request(page(1));
    queue.pump((id) => sent.push(id) > 0, (id) => failed.push(id));
    expect(FACE_PHOTOS_IN_FLIGHT).toBe(3);
    expect(sent).toEqual(["p1c0", "p1c1", "p1c2"]);
    queue.done("P1C1 ");
    queue.pump((id) => sent.push(id) > 0, (id) => failed.push(id));
    expect(sent).toEqual(["p1c0", "p1c1", "p1c2", "p1c3"]);
    queue.done("p1c0");
    queue.pump(() => false, (id) => failed.push(id));
    expect(failed).toEqual(["p1c4", "p1c5"]);
    expect(queue.view()).toEqual({ pending: [], inFlight: ["p1c2", "p1c3"] });
  });

  it("листание: снимки страницы на экране уходят первыми, просьбы пролистанных отброшены", () => {
    const queue = new FacePhotoQueue();
    const sent: string[] = [];
    const send = (id: string): boolean => sent.push(id) > 0;
    // Утром 17.12 оператор листал по странице в 2–3 с: раньше страница 16 ждала снимки страниц 3–15.
    for (let n = 1; n <= 5; n += 1) {
      queue.request(page(n));
      queue.pump(send, () => undefined);
    }
    expect(sent).toEqual(["p1c0", "p1c1", "p1c2"]);
    expect(queue.view().pending).toEqual(page(5));
    for (const id of ["p1c0", "p1c1", "p1c2"]) queue.done(id);
    queue.pump(send, () => undefined);
    expect(sent.slice(3)).toEqual(["p5c0", "p5c1", "p5c2"]);
  });

  it("снимок в полёте второй раз не просится; повтор id в просьбе — один раз", () => {
    const queue = new FacePhotoQueue(2);
    const sent: string[] = [];
    queue.request(["a", "b", "c", "c"]);
    queue.pump((id) => sent.push(id) > 0, () => undefined);
    queue.request(["b", "c", "d"]);
    expect(queue.view().pending).toEqual(["c", "d"]);
  });

  it("новый сеанс: ответы в полёте потеряны — счёт заново; новый список — ждущие прочь", () => {
    const queue = new FacePhotoQueue();
    const sent: string[] = [];
    const send = (id: string): boolean => sent.push(id) > 0;
    queue.request(page(1));
    queue.pump(send, () => undefined);
    queue.reset();
    queue.request(page(1));
    queue.pump(send, () => undefined);
    expect(sent).toEqual(["p1c0", "p1c1", "p1c2", "p1c0", "p1c1", "p1c2"]);
    queue.clearPending();
    expect(queue.view()).toEqual({ pending: [], inFlight: ["p1c0", "p1c1", "p1c2"] });
  });

  it("снимок карточки «кто перед роботом» (#5767) — первым; листание страниц и новый список его не отбрасывают", () => {
    const queue = new FacePhotoQueue();
    const sent: string[] = [];
    const send = (id: string): boolean => sent.push(id) > 0;
    queue.request(page(1));
    queue.pump(send, () => undefined); // три в полёте — карточке ждать места
    queue.requestFirst("5a1f0000-7c2d");
    queue.requestFirst("5A1F0000-7C2D "); // второй раз не встаёт
    queue.request(page(2));
    queue.clearPending();
    expect(queue.view().pending).toEqual(["5a1f0000-7c2d"]);
    queue.request(page(3));
    queue.done("p1c0");
    queue.pump(send, () => undefined);
    expect(sent.slice(3)).toEqual(["5a1f0000-7c2d"]);
    queue.requestFirst("5a1f0000-7c2d"); // в полёте — второй раз не просится
    queue.done("p1c1");
    queue.pump(send, () => undefined);
    expect(sent.slice(4)).toEqual(["p3c0"]);
    queue.requestFirst("x1");
    queue.reset();
    expect(queue.view()).toEqual({ pending: [], inFlight: [] });
  });

  it("сбой связи — не «нет снимка»", () => {
    for (const reason of ["timeout", "busy", "unavailable", "offline", "call_failed"]) {
      expect(transientPhotoFailure(reason)).toBe(true);
    }
    for (const reason of ["no_snapshot", "person_not_found", "exhibition_mode", null]) {
      expect(transientPhotoFailure(reason)).toBe(false);
    }
  });
});
