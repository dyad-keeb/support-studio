// slicer_worker.js - runs sliceMesh off the main thread.
import { sliceMesh } from './slicer.js';
self.onmessage = (ev) => {
  const { id, positions, options } = ev.data;
  try {
    const result = sliceMesh(positions, options);
    const transfer = [result.area.buffer, result.islands.buffer, result.regions.buffer, result.segCount.buffer, result.segOffsets.buffer, result.overhangMask.buffer, result.overhangArea.buffer];
    if (result.segments) transfer.push(result.segments.buffer);
    self.postMessage({ id, result }, transfer);
  } catch (e) {
    self.postMessage({ id, error: String(e && e.message || e) });
  }
};
