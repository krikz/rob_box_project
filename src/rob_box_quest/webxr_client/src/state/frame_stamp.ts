// Время съёмки кадра камеры (#5785): консоль кладёт штамп ROS кадра в JPEG комментарием `rbts:<секунды эпохи>`
// сразу после SOI (`streams/frame_stamp.py`, meta-quest-api.md §4.3). Читается по первым байтам, до декода.

const TAG = [0x72, 0x62, 0x74, 0x73, 0x3a]; // "rbts:"

/** Штамп кадра, секунды эпохи; нет комментария со штампом — `null`. */
export function jpegStampSeconds(jpeg: Uint8Array): number | null {
  if (jpeg.length < 6 + TAG.length || jpeg[0] !== 0xff || jpeg[1] !== 0xd8 || jpeg[2] !== 0xff || jpeg[3] !== 0xfe) {
    return null;
  }
  const length = (jpeg[4] << 8) | jpeg[5];
  if (length < 2 + TAG.length || 4 + length > jpeg.length) return null;
  for (let i = 0; i < TAG.length; i += 1) if (jpeg[6 + i] !== TAG[i]) return null;
  let digits = "";
  for (let i = 6 + TAG.length; i < 4 + length; i += 1) digits += String.fromCharCode(jpeg[i]);
  const seconds = Number(digits);
  return Number.isFinite(seconds) && seconds > 0 ? seconds : null;
}

/** Вставить штамп в JPEG (симулятор шлёт кадры со штампом, как консоль); не JPEG или уже со штампом — как есть. */
export function stampJpeg(jpeg: Uint8Array, seconds: number): Uint8Array {
  if (jpeg.length < 4 || jpeg[0] !== 0xff || jpeg[1] !== 0xd8 || !(seconds > 0) || jpegStampSeconds(jpeg) !== null) {
    return jpeg;
  }
  const text = `rbts:${seconds.toFixed(6)}`;
  const out = new Uint8Array(jpeg.length + 4 + text.length);
  out.set(jpeg.subarray(0, 2), 0);
  out.set([0xff, 0xfe, ((text.length + 2) >> 8) & 0xff, (text.length + 2) & 0xff], 2);
  for (let i = 0; i < text.length; i += 1) out[6 + i] = text.charCodeAt(i);
  out.set(jpeg.subarray(2), 6 + text.length);
  return out;
}
