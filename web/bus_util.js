/* Rolling 1-second CAN bus utilization tracker over 1 / 2 / 5 minute windows.
 *
 * DroneCAN on Classic CAN 2.0B uses 29-bit extended data frames. An unstuffed
 * full 8-byte extended CAN frame occupies 131 bit times on the wire:
 *   SOF(1) + BaseID(11) + SRR(1) + IDE(1) + ExtID(18) + RTR(1) + r1(1) + r0(1)
 *   + DLC(4) + Data(64) + CRC(15) + CRCdel(1) + ACK(1) + ACKdel(1) + EOF(7) + IFS(3)
 *   = 131 bits -> max ~7,633.6 full frames/s at 1 Mbps.
 *
 * Each completed 1-second bucket computes utilization as:
 *   actual_frames_in_sec / max_frames_per_sec(active_bitrate) * 100%
 */

export const CAN_EXT_8B_BITS = 131;
export const UTIL_WINDOWS_SEC = [60, 120, 300];
export const UTIL_HISTORY_MAX_SEC = 300;

export function maxCanFramesPerSec(bitrateBps) {
  const b = Number(bitrateBps);
  if (!Number.isFinite(b) || b <= 0) return 0;
  return b / CAN_EXT_8B_BITS;
}

export function calcFrameUtilizationPct(frameCount, bitrateBps) {
  const maxFps = maxCanFramesPerSec(bitrateBps);
  if (maxFps <= 0) return null;
  const pct = (Math.max(0, Number(frameCount) || 0) / maxFps) * 100;
  return Math.min(100, pct);
}

export function formatUtilPct(pct) {
  if (pct === null || pct === undefined || !Number.isFinite(pct)) return '—';
  if (pct <= 0) return '0.0%';
  if (pct < 0.1) return `${pct.toFixed(2)}%`;
  if (pct >= 99.95) return '100%';
  return `${pct.toFixed(1)}%`;
}

export function formatUtilPair(stats) {
  if (!stats || stats.sampleCount === 0 || stats.avgPct === null || stats.peakPct === null) {
    return '—';
  }
  const fmt = (v) => {
    if (v <= 0) return '0.0';
    if (v < 0.1) return v.toFixed(2);
    if (v >= 99.95) return '100';
    return v.toFixed(1);
  };
  return `${fmt(stats.avgPct)}/${fmt(stats.peakPct)}%`;
}

export class BusUtilizationTracker {
  constructor({ maxSeconds = UTIL_HISTORY_MAX_SEC } = {}) {
    this.maxSeconds = Math.max(60, Math.trunc(maxSeconds) || UTIL_HISTORY_MAX_SEC);
    this.samples = []; // Completed 1-sec buckets: { sec, frames, bitrate, utilPct }
    this._curSec = null;
    this._curFrames = 0;
    this._curBitrate = 0;
    this.active = false;
  }

  reset({ active = false } = {}) {
    this.samples = [];
    this._curSec = null;
    this._curFrames = 0;
    this._curBitrate = 0;
    this.active = Boolean(active);
  }

  setActive(active) {
    this.active = Boolean(active);
  }

  _pushCompleted(sec, frames, bitrate) {
    const br = Number(bitrate) > 0 ? Number(bitrate) : 0;
    this.samples.push({
      sec,
      frames,
      bitrate: br,
      utilPct: calcFrameUtilizationPct(frames, br),
    });
    if (this.samples.length > this.maxSeconds) {
      this.samples.splice(0, this.samples.length - this.maxSeconds);
    }
  }

  _advance(nowMs, bitrateBps) {
    const sec = Math.floor(nowMs / 1000);
    const br = Number(bitrateBps) > 0 ? Number(bitrateBps) : 0;

    if (this._curSec === null) {
      this._curSec = sec;
      this._curFrames = 0;
      this._curBitrate = br;
      return;
    }

    if (sec < this._curSec) {
      // Clock stepped backwards; keep accumulating in current bucket safely.
      if (br > 0) this._curBitrate = br;
      return;
    }

    if (sec > this._curSec) {
      const finishedBitrate = this._curBitrate > 0 ? this._curBitrate : br;
      this._pushCompleted(this._curSec, this._curFrames, finishedBitrate);

      // Fill any quiet 1-sec gaps (bounded to maxSeconds so sleep/resume stays fast).
      const gapCount = sec - this._curSec - 1;
      if (gapCount > 0) {
        const fillCount = Math.min(gapCount, this.maxSeconds);
        const startGapSec = sec - fillCount;
        for (let s = startGapSec; s < sec; s++) {
          this._pushCompleted(s, 0, br);
        }
      }

      this._curSec = sec;
      this._curFrames = 0;
      this._curBitrate = br;
    } else if (br > 0) {
      this._curBitrate = br;
    }
  }

  recordFrame(nowMs, bitrateBps) {
    this.active = true;
    this._advance(nowMs, bitrateBps);
    this._curFrames++;
  }

  tick(nowMs, bitrateBps) {
    if (!this.active && this._curSec === null) return;
    this._advance(nowMs, bitrateBps);
  }

  getWindowStats(windowSec) {
    const n = Math.max(1, Math.min(this.maxSeconds, Math.trunc(windowSec)));
    const slice = this.samples.length > n ? this.samples.slice(this.samples.length - n) : this.samples;

    let validCount = 0;
    let sumPct = 0;
    let peakPct = 0;
    let sumFrames = 0;
    let peakFrames = 0;

    for (let i = 0; i < slice.length; i++) {
      const s = slice[i];
      if (s.utilPct === null) continue;
      validCount++;
      sumPct += s.utilPct;
      if (s.utilPct > peakPct) peakPct = s.utilPct;
      sumFrames += s.frames;
      if (s.frames > peakFrames) peakFrames = s.frames;
    }

    if (validCount === 0) {
      return {
        windowSec: n,
        sampleCount: 0,
        avgPct: null,
        peakPct: null,
        avgFps: 0,
        peakFps: 0,
      };
    }

    return {
      windowSec: n,
      sampleCount: validCount,
      avgPct: sumPct / validCount,
      peakPct,
      avgFps: sumFrames / validCount,
      peakFps: peakFrames,
    };
  }

  getSummary() {
    return {
      m1: this.getWindowStats(60),
      m2: this.getWindowStats(120),
      m5: this.getWindowStats(300),
      totalSamples: this.samples.length,
    };
  }
}
