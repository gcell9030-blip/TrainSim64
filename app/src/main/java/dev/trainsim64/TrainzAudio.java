package dev.trainsim64;

import android.media.AudioFormat;
import android.media.AudioManager;
import android.media.AudioTrack;
import java.io.File;
import java.io.RandomAccessFile;
import java.util.Locale;

public final class TrainzAudio {
    private static final int SR = 22050;
    private static final Object LOCK = new Object();
    private static volatile boolean running = false, active = false, hornHeld = false, muted = false;
    private static volatile int targetNotch = 1;
    private static Thread worker;
    private static AudioTrack track;
    private static short[] hornStart, hornLoop, hornEnd, hornSingle;
    private static final short[][] IDLE = new short[9][], UP = new short[9][], DOWN = new short[9][];
    private static short[] engClip;
    private static int engNotch = 1, engPos = 0, hornState = 0, hornPos = 0;
    private static boolean engTrans = false, prevHorn = false;
    private static String lastKey = "";
    private static volatile int loadSeq = 0;

    private static int u16(byte[] b, int o) { return (b[o] & 255) | ((b[o + 1] & 255) << 8); }
    private static int i32(byte[] b, int o) {
        return (b[o] & 255) | ((b[o + 1] & 255) << 8) | ((b[o + 2] & 255) << 16) | (b[o + 3] << 24);
    }

    private static File findCi(String dir, String name) {
        if (dir == null || dir.isEmpty()) return null;
        File d = new File(dir); File[] ls = d.listFiles(); if (ls == null) return null;
        String tgt = name.toLowerCase(Locale.ROOT);
        for (File f : ls) if (f.isFile() && f.getName().toLowerCase(Locale.ROOT).equals(tgt)) return f;
        return null;
    }

    private static short[] readWav(File f) {
        if (f == null || !f.isFile()) return null;
        try (RandomAccessFile raf = new RandomAccessFile(f, "r")) {
            long len = raf.length(); if (len < 44) return null;
            byte[] hdr = new byte[12]; raf.readFully(hdr);
            if (hdr[0]!='R'||hdr[1]!='I'||hdr[2]!='F'||hdr[3]!='F'||hdr[8]!='W'||hdr[9]!='A'||hdr[10]!='V'||hdr[11]!='E') return null;
            int fmt = 0, ch = 1, sr = SR, bps = 16; long pos = 12, dOff = -1; int dLen = 0;
            byte[] chh = new byte[8];
            while (pos + 8 <= len) {
                raf.seek(pos); raf.readFully(chh); int sz = i32(chh, 4);
                if (sz < 0 || pos + 8L + sz > len) break;
                if (chh[0]=='f'&&chh[1]=='m'&&chh[2]=='t'&&chh[3]==' ' && sz >= 16) {
                    byte[] fb = new byte[16]; raf.readFully(fb);
                    fmt = u16(fb, 0); ch = u16(fb, 2); sr = i32(fb, 4); bps = u16(fb, 14);
                } else if (chh[0]=='d'&&chh[1]=='a'&&chh[2]=='t'&&chh[3]=='a') { dOff = pos + 8; dLen = sz; break; }
                pos += 8L + ((sz + 1L) & ~1L);
            }
            if (fmt != 1 || dOff < 0 || sr <= 0 || ch < 1 || ch > 2 || (bps != 8 && bps != 16 && bps != 24)) return null;
            int fb = ch * (bps / 8), frames = Math.min(dLen / fb, sr * 12);
            byte[] raw = new byte[frames * fb]; raf.seek(dOff); raf.readFully(raw);
            int outN = Math.max(1, (int)((long) frames * SR / sr)); short[] out = new short[outN];
            for (int i = 0; i < outN; ++i) {
                float p = (float) i * sr / SR; int a = Math.min(frames - 1, (int) p), b = Math.min(frames - 1, a + 1);
                float t = p - a, sa = 0, sb = 0;
                for (int c = 0; c < ch; ++c) { sa += sample(raw, a*fb + c*(bps/8), bps); sb += sample(raw, b*fb + c*(bps/8), bps); }
                out[i] = (short) Math.max(-32767, Math.min(32767, (int)((sa + (sb - sa) * t) / ch)));
            }
            return out;
        } catch (Throwable ignored) { return null; }
    }

    private static float sample(byte[] d, int o, int bps) {
        if (bps == 8) return ((d[o] & 255) - 128) * 256.0f;
        if (bps == 16) return (short)((d[o] & 255) | (d[o + 1] << 8));
        return (((d[o] & 255) | ((d[o + 1] & 255) << 8) | (d[o + 2] << 16)) >> 8);
    }

    public static void loadMod(String carDir, String hornDir, String engDir) {
        final String cDir = carDir == null ? "" : carDir;
        final String hDir = hornDir == null ? "" : hornDir;
        final String eDir = engDir == null ? "" : engDir;
        final String key = cDir + "|" + hDir + "|" + eDir;
        if (key.equals(lastKey)) return;
        lastKey = key;
        final int seq = ++loadSeq;
        Thread t = new Thread(() -> {
            try {
                short[] hs = readWav(findCi(hDir, "horn_start.wav"));
                short[] hl = readWav(findCi(hDir, "horn_loop.wav"));
                short[] he = readWav(findCi(hDir, "horn_end.wav"));
                short[] h1 = readWav(findCi(hDir, "horn.wav"));
                short[][] id = new short[9][], up = new short[9][], dn = new short[9][];
                for (int n = 1; n <= 8; ++n) {
                    if (seq != loadSeq) return;
                    id[n] = readWav(findCi(eDir, "idle " + n + ".wav"));
                    if (n < 8) up[n] = readWav(findCi(eDir, "up " + n + " - " + (n + 1) + ".wav"));
                    if (n > 1) dn[n] = readWav(findCi(eDir, "down " + n + " - " + (n - 1) + ".wav"));
                }
                if (id[1] == null) id[1] = readWav(findCi(cDir, "idle.wav"));
                if (seq != loadSeq) return;
                synchronized (LOCK) {
                    hornStart = hs; hornLoop = hl; hornEnd = he; hornSingle = h1;
                    System.arraycopy(id, 0, IDLE, 0, 9); System.arraycopy(up, 0, UP, 0, 9); System.arraycopy(dn, 0, DOWN, 0, 9);
                    engNotch = 1; engTrans = false; engPos = 0; hornState = 0; hornPos = 0; engClip = IDLE[1];
                    for (int n = 1; n <= 8 && engClip == null; ++n) { engClip = IDLE[n]; engNotch = n; }
                }
                ensureThread();
            } catch (Throwable ignored) {}
        }, "TrainzAudioLoad");
        t.setDaemon(true);
        t.start();
    }

    public static void setState(int notch0to8, boolean driveActive, boolean hornDown, boolean isMuted) {
        targetNotch = Math.max(1, Math.min(8, notch0to8 <= 0 ? 1 : notch0to8));
        active = driveActive; hornHeld = hornDown; muted = isMuted;
        if (driveActive || hornDown) ensureThread();
    }

    public static void setPaused(boolean p) { muted = p; if (p) hornHeld = false; }

    private static void ensureThread() {
        if (running) return;
        running = true;
        worker = new Thread(() -> {
            int minB = AudioTrack.getMinBufferSize(SR, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT);
            if (minB <= 0) minB = 4096;
            track = new AudioTrack(AudioManager.STREAM_MUSIC, SR, AudioFormat.CHANNEL_OUT_MONO,
                    AudioFormat.ENCODING_PCM_16BIT, Math.max(minB, 4096), AudioTrack.MODE_STREAM);
            if (track.getState() != AudioTrack.STATE_INITIALIZED) { running = false; return; }
            track.play(); short[] buf = new short[1024];
            while (running) {
                if (muted || (!active && hornState == 0 && !hornHeld)) {
                    try { Thread.sleep(30); } catch (InterruptedException ignored) {}
                    continue;
                }
                synchronized (LOCK) {
                    boolean hh = hornHeld;
                    if (hh && !prevHorn) {
                        if (hornStart != null && hornLoop != null) { hornState = 1; hornPos = 0; }
                        else if (hornLoop != null) { hornState = 2; hornPos = 0; }
                        else if (hornSingle != null) { hornState = 4; hornPos = 0; }
                    }
                    prevHorn = hh;
                    for (int i = 0; i < buf.length; ++i) {
                        float e = 0.0f, h = 0.0f;
                        if (active && engClip != null && engClip.length > 0) {
                            e = engClip[engPos++];
                            if (engPos >= engClip.length) {
                                engPos = 0;
                                if (engTrans) { engTrans = false; engClip = nearestIdle(engNotch); }
                                else if (targetNotch > engNotch && engNotch < 8) {
                                    if (UP[engNotch] != null) { engClip = UP[engNotch]; engNotch++; engTrans = true; }
                                    else { engNotch = targetNotch; engClip = nearestIdle(engNotch); }
                                } else if (targetNotch < engNotch && engNotch > 1) {
                                    if (DOWN[engNotch] != null) { engClip = DOWN[engNotch]; engNotch--; engTrans = true; }
                                    else { engNotch = targetNotch; engClip = nearestIdle(engNotch); }
                                }
                            }
                        }
                        if (hornState == 1 && hornStart != null) {
                            h = hornStart[hornPos++];
                            if (hornPos >= hornStart.length) { hornPos = 0; hornState = hh ? 2 : (hornEnd != null ? 3 : 0); }
                        } else if (hornState == 2 && hornLoop != null) {
                            h = hornLoop[hornPos++];
                            if (hornPos >= hornLoop.length) hornPos = 0;
                            if (!hh) { hornPos = 0; hornState = (hornEnd != null) ? 3 : 0; }
                        } else if (hornState == 3 && hornEnd != null) {
                            h = hornEnd[hornPos++]; if (hornPos >= hornEnd.length) { hornPos = 0; hornState = 0; }
                        } else if (hornState == 4 && hornSingle != null) {
                            h = hornSingle[hornPos++]; if (hornPos >= hornSingle.length) { hornPos = 0; hornState = 0; }
                        }
                        buf[i] = (short) Math.max(-32767, Math.min(32767, (int)(e * 0.52f + h * 0.72f)));
                    }
                }
                track.write(buf, 0, buf.length);
            }
        }, "TrainzAudio");
        worker.setDaemon(true); worker.start();
    }

    private static short[] nearestIdle(int n) {
        if (IDLE[n] != null) return IDLE[n];
        for (int d = 1; d <= 8; ++d) {
            if (n - d >= 1 && IDLE[n - d] != null) return IDLE[n - d];
            if (n + d <= 8 && IDLE[n + d] != null) return IDLE[n + d];
        }
        return engClip;
    }
}
