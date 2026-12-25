package dev.trainsim64;

import android.media.AudioFormat;
import android.media.AudioManager;
import android.media.AudioTrack;
import android.util.Log;
import java.io.File;
import java.io.FileWriter;
import java.io.RandomAccessFile;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public final class TrainzAudio {
    private static final int SR = 22050, XFADE = 1102;
    private static final Object LOCK = new Object();
    private static volatile boolean running = false, active = false, hornHeld = false, muted = false;
    private static volatile int rawNotch = 0, loadSeq = 0;
    private static Thread worker;
    private static AudioTrack track;
    private static short[] hornStart, hornLoop, hornEnd, hornSingle, engClip, engFadeFrom;
    private static final short[][] IDLE = new short[10][], UP = new short[10][], DOWN = new short[10][];
    private static int engNotch = 1, engPos = 0, engFadePos = 0, fadeLen = 0, fadeRem = 0, hornState = 0, hornPos = 0;
    private static boolean engTrans = false, prevHorn = false, hasMultiIdle = false, hasIdle9 = false;
    private static float pitchPhase = 0f, curPitch = 1f, curGain = 0.5f;
    private static String lastKey = "";

    private static int u16(byte[] b, int o) { return (b[o] & 255) | ((b[o + 1] & 255) << 8); }
    private static int i32(byte[] b, int o) { return (b[o] & 255) | ((b[o + 1] & 255) << 8) | ((b[o + 2] & 255) << 16) | (b[o + 3] << 24); }
    private static String norm(String n) {
        String s = n.toLowerCase(Locale.ROOT);
        if (s.endsWith(".wav")) s = s.substring(0, s.length() - 4);
        return s.replaceAll("[^a-z0-9]+", " ").trim();
    }
    private static void listWavs(File d, int depth, List<File> out) {
        if (d == null || !d.isDirectory() || depth < 0) return;
        File[] ls = d.listFiles(); if (ls == null) return;
        for (File f : ls) {
            if (f.getName().startsWith(".")) continue;
            if (f.isFile() && f.getName().toLowerCase(Locale.ROOT).endsWith(".wav")) out.add(f);
            else if (f.isDirectory() && depth > 0) listWavs(f, depth - 1, out);
        }
    }
    private static File findMatch(List<File> fs, String... keys) {
        for (String k : keys) {
            String kc = k.replace(" ", "");
            for (File f : fs) {
                String nf = norm(f.getName());
                if (nf.equals(k) || nf.replace(" ", "").equals(kc)) return f;
            }
        }
        return null;
    }
    private static void logDiag(String msg) {
        Log.i("TrainzAudio", msg);
        try (FileWriter fw = new FileWriter("/storage/emulated/0/TrainSim64/audio_debug.log", false)) {
            fw.write(msg + "\n");
        } catch (Throwable ignored) {}
    }
    private static float sample(byte[] d, int o, int fmt, int bps) {
        if (fmt == 3 && bps == 32) return Math.max(-1f, Math.min(1f, Float.intBitsToFloat(i32(d, o)))) * 32767f;
        if (bps == 8) return ((d[o] & 255) - 128) * 256f;
        if (bps == 16) return (short)((d[o] & 255) | (d[o + 1] << 8));
        if (bps == 24) return (((d[o] & 255) | ((d[o + 1] & 255) << 8) | (d[o + 2] << 16)) >> 8);
        return i32(d, o) / 65536f;
    }
    private static short[] readWav(File f) {
        if (f == null || !f.isFile()) return null;
        try (RandomAccessFile raf = new RandomAccessFile(f, "r")) {
            long len = raf.length(); if (len < 44) return null;
            byte[] hdr = new byte[12]; raf.readFully(hdr);
            if (hdr[0]!='R'||hdr[1]!='I'||hdr[2]!='F'||hdr[3]!='F'||hdr[8]!='W'||hdr[9]!='A'||hdr[10]!='V'||hdr[11]!='E') return null;
            int fmt = 0, ch = 1, sr = SR, bps = 16; long pos = 12, dOff = -1; int dLen = 0; byte[] chh = new byte[8];
            while (pos + 8 <= len) {
                raf.seek(pos); raf.readFully(chh); int sz = i32(chh, 4);
                if (sz < 0 || pos + 8L + sz > len) break;
                if (chh[0]=='f'&&chh[1]=='m'&&chh[2]=='t'&&chh[3]==' ' && sz >= 16) {
                    byte[] fb = new byte[16]; raf.readFully(fb);
                    fmt = u16(fb, 0); ch = u16(fb, 2); sr = i32(fb, 4); bps = u16(fb, 14);
                } else if (chh[0]=='d'&&chh[1]=='a'&&chh[2]=='t'&&chh[3]=='a') { dOff = pos + 8; dLen = sz; break; }
                pos += 8L + ((sz + 1L) & ~1L);
            }
            if ((fmt != 1 && fmt != 3) || dOff < 0 || sr <= 0 || ch < 1 || ch > 2) return null;
            if ((fmt == 1 && bps != 8 && bps != 16 && bps != 24 && bps != 32) || (fmt == 3 && bps != 32)) return null;
            int fb = ch * (bps / 8), frames = Math.min(dLen / fb, sr * 12);
            byte[] raw = new byte[frames * fb]; raf.seek(dOff); raf.readFully(raw);
            int outN = Math.max(1, (int)((long) frames * SR / sr)); short[] out = new short[outN];
            for (int i = 0; i < outN; ++i) {
                float p = (float) i * sr / SR; int a = Math.min(frames - 1, (int) p), b = Math.min(frames - 1, a + 1);
                float t = p - a, sa = 0, sb = 0;
                for (int c = 0; c < ch; ++c) { sa += sample(raw, a*fb + c*(bps/8), fmt, bps); sb += sample(raw, b*fb + c*(bps/8), fmt, bps); }
                out[i] = (short) Math.max(-32767, Math.min(32767, (int)((sa + (sb - sa) * t) / ch)));
            }
            return out;
        } catch (Throwable ignored) { return null; }
    }
    public static void loadMod(String carDir, String hornDir, String engDir) {
        final String cDir = carDir == null ? "" : carDir, hDir = hornDir == null ? "" : hornDir, eDir = engDir == null ? "" : engDir;
        final String key = cDir + "|" + hDir + "|" + eDir; if (key.equals(lastKey)) return; lastKey = key;
        final int seq = ++loadSeq;
        Thread t = new Thread(() -> {
            try {
                List<File> hF = new ArrayList<>(), eF = new ArrayList<>(), cF = new ArrayList<>();
                if (!hDir.isEmpty()) listWavs(new File(hDir), 1, hF);
                if (!eDir.isEmpty()) listWavs(new File(eDir), 1, eF);
                if (!cDir.isEmpty()) listWavs(new File(cDir), 0, cF);
                short[] hs = readWav(findMatch(hF, "horn start", "start"));
                short[] hl = readWav(findMatch(hF, "horn loop", "loop"));
                short[] he = readWav(findMatch(hF, "horn end", "end"));
                short[] h1 = readWav(findMatch(hF, "horn", "klakson"));
                if (h1 == null) h1 = readWav(findMatch(cF, "horn", "klakson"));
                short[][] id = new short[10][], up = new short[10][], dn = new short[10][];
                for (int n = 1; n <= 9; ++n) {
                    if (seq != loadSeq) return;
                    id[n] = readWav(findMatch(eF, "idle " + n, "notch " + n, "run " + n, "n " + n));
                    if (n < 9) up[n] = readWav(findMatch(eF, "up " + n + " " + (n + 1), "ramp up " + n + " " + (n + 1), "up " + n));
                    if (n > 1) dn[n] = readWav(findMatch(eF, "down " + n + " " + (n - 1), "ramp down " + n + " " + (n - 1), "down " + n));
                }
                short[] id0 = readWav(findMatch(eF, "idle 0", "notch 0", "run 0"));
                if (id[8] == null && id0 != null) { for (int n = 8; n >= 2; --n) id[n] = id[n - 1]; id[1] = id0; }
                if (id[1] == null) id[1] = readWav(findMatch(eF, "idle", "engine"));
                if (id[1] == null) id[1] = readWav(findMatch(cF, "idle", "engine"));
                if (seq != loadSeq) return;
                int idC = 0, upC = 0, dnC = 0;
                for (int n = 1; n <= 9; ++n) { if (id[n] != null) idC++; if (up[n] != null) upC++; if (dn[n] != null) dnC++; }
                synchronized (LOCK) {
                    hornStart = hs; hornLoop = hl; hornEnd = he; hornSingle = h1;
                    System.arraycopy(id, 0, IDLE, 0, 10); System.arraycopy(up, 0, UP, 0, 10); System.arraycopy(dn, 0, DOWN, 0, 10);
                    hasMultiIdle = idC >= 2; hasIdle9 = id[9] != null;
                    engNotch = 1; engTrans = false; engPos = 0; fadeRem = 0; engFadeFrom = null; pitchPhase = 0f;
                    hornState = 0; hornPos = 0; engClip = IDLE[1];
                    for (int n = 1; n <= 9 && engClip == null; ++n) { engClip = IDLE[n]; engNotch = n; }
                }
                logDiag("AUDIO v0.9.0c | horn=" + hDir + " (" + hF.size() + " wav) | eng=" + eDir + " (" + eF.size() + " wav) | id=" + idC + " up=" + upC + " dn=" + dnC + " hs/hl/he/h1=" + (hs!=null?1:0)+(hl!=null?1:0)+(he!=null?1:0)+(h1!=null?1:0));
                ensureThread();
            } catch (Throwable ex) { logDiag("AUDIO ERR: " + ex); }
        }, "TrainzAudioLoad");
        t.setDaemon(true); t.start();
    }
    public static void setState(int notch0to8, boolean driveActive, boolean hornDown, boolean isMuted) {
        rawNotch = Math.max(0, Math.min(8, notch0to8)); active = driveActive; hornHeld = hornDown; muted = isMuted;
        if (driveActive || hornDown) ensureThread();
    }
    public static void setPaused(boolean p) { muted = p; if (p) hornHeld = false; }
    private static int calcTargetNotch() {
        return hasIdle9 ? (rawNotch + 1) : Math.max(1, Math.min(8, Math.round(1f + rawNotch * 7f / 8f)));
    }
    private static void switchEng(short[] next, boolean trans) {
        if (next == null || next.length == 0) return;
        if (engClip != null && engClip.length > 0) {
            engFadeFrom = engClip; engFadePos = Math.min(engPos, engClip.length - 1);
            fadeLen = Math.min(XFADE, Math.min(next.length, 2048)); fadeRem = fadeLen;
        } else fadeRem = 0;
        engClip = next; engPos = 0; pitchPhase = 0f; engTrans = trans;
    }
    private static short[] nearestIdle(int n) {
        if (n >= 1 && n <= 9 && IDLE[n] != null) return IDLE[n];
        for (int d = 1; d <= 9; ++d) {
            if (n - d >= 1 && IDLE[n - d] != null) return IDLE[n - d];
            if (n + d <= 9 && IDLE[n + d] != null) return IDLE[n + d];
        }
        return engClip;
    }
    private static void ensureThread() {
        if (running) return; running = true;
        worker = new Thread(() -> {
            int minB = AudioTrack.getMinBufferSize(SR, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT);
            track = new AudioTrack(AudioManager.STREAM_MUSIC, SR, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT, Math.max(minB <= 0 ? 4096 : minB, 4096), AudioTrack.MODE_STREAM);
            if (track.getState() != AudioTrack.STATE_INITIALIZED) { running = false; return; }
            track.play(); short[] buf = new short[1024];
            while (running) {
                if (muted || (!active && hornState == 0 && !hornHeld)) { try { Thread.sleep(25); } catch (InterruptedException ignored) {} continue; }
                synchronized (LOCK) {
                    boolean hh = hornHeld; int tgt = calcTargetNotch();
                    if (hh && !prevHorn) {
                        if (hornStart != null && hornLoop != null) { hornState = 1; hornPos = 0; }
                        else if (hornLoop != null) { hornState = 2; hornPos = 0; }
                        else if (hornSingle != null) { hornState = 4; hornPos = 0; }
                    }
                    prevHorn = hh;
                    if (active && engClip != null && !engTrans && tgt != engNotch) {
                        if (tgt > engNotch && engNotch < 9) {
                            if (UP[engNotch] != null) { switchEng(UP[engNotch], true); engNotch++; }
                            else { engNotch = tgt; switchEng(nearestIdle(engNotch), false); }
                        } else if (tgt < engNotch && engNotch > 1) {
                            if (DOWN[engNotch] != null) { switchEng(DOWN[engNotch], true); engNotch--; }
                            else { engNotch = tgt; switchEng(nearestIdle(engNotch), false); }
                        }
                    }
                    float wantP = hasMultiIdle ? 1f : (0.88f + rawNotch * 0.10f), wantG = hasMultiIdle ? (0.50f + (engNotch - 1) * 0.025f) : (0.44f + rawNotch * 0.04f);
                    for (int i = 0; i < buf.length; ++i) {
                        curPitch += (wantP - curPitch) * 0.0008f; curGain += (wantG - curGain) * 0.001f;
                        float e = 0f, h = 0f;
                        if (active && engClip != null && engClip.length > 0) {
                            e = engClip[engPos];
                            if (fadeRem > 0 && engFadeFrom != null && engFadeFrom.length > 0) {
                                float k = 1f - (float) fadeRem / fadeLen;
                                e = engFadeFrom[engFadePos % engFadeFrom.length] * (1f - k) + e * k;
                                if (++engFadePos >= engFadeFrom.length) engFadePos = 0;
                                fadeRem--;
                            }
                            if (hasMultiIdle) engPos++;
                            else { pitchPhase += curPitch; int st = (int) pitchPhase; pitchPhase -= st; engPos += Math.max(1, st); }
                            if (engPos >= engClip.length) {
                                engPos = 0; pitchPhase = 0f;
                                if (engTrans) { engTrans = false; switchEng(nearestIdle(engNotch), false); }
                            }
                        }
                        if (hornState == 1 && hornStart != null) { h = hornStart[hornPos++]; if (hornPos >= hornStart.length) { hornPos = 0; hornState = hh ? 2 : (hornEnd != null ? 3 : 0); } }
                        else if (hornState == 2 && hornLoop != null) { h = hornLoop[hornPos++]; if (hornPos >= hornLoop.length) hornPos = 0; if (!hh) { hornPos = 0; hornState = hornEnd != null ? 3 : 0; } }
                        else if (hornState == 3 && hornEnd != null) { h = hornEnd[hornPos++]; if (hornPos >= hornEnd.length) { hornPos = 0; hornState = 0; } }
                        else if (hornState == 4 && hornSingle != null) { h = hornSingle[hornPos++]; if (hornPos >= hornSingle.length) { hornPos = 0; hornState = 0; } }
                        buf[i] = (short) Math.max(-32767, Math.min(32767, (int)(e * curGain + h * 0.72f)));
                    }
                }
                track.write(buf, 0, buf.length);
            }
        }, "TrainzAudio");
        worker.setDaemon(true); worker.start();
    }
}
