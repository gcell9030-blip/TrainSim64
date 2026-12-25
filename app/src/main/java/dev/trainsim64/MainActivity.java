package dev.trainsim64;

import android.app.Activity;
import android.content.SharedPreferences;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Typeface;
import android.media.AudioAttributes;
import android.media.AudioFormat;
import android.media.AudioTrack;
import android.opengl.GLSurfaceView;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.View;
import android.view.WindowInsets;
import android.view.WindowInsetsController;
import android.view.WindowManager;

import java.util.Calendar;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

public class MainActivity extends Activity {

    static { System.loadLibrary("trainsim"); }

    private static final int FONT_W = 1024, FONT_H = 768;
    private static final String PREF = "trainsim64_cfg";
    private static final String[] KEYS = {"aa","sh","rs","fg","dt","fps","mph","snd"};

    private GLSurfaceView glView;
    private byte[] fontPixels;
    private float[] fontAdv;
    private final Handler handler = new Handler(Looper.getMainLooper());
    private volatile boolean hornBusy = false;

    private final Runnable tickTask = new Runnable() {
        @Override public void run() {
            Calendar cal = Calendar.getInstance();
            nativeSetClock(cal.get(Calendar.HOUR_OF_DAY), cal.get(Calendar.MINUTE));
            if (nativeConsumeHorn()) playHorn();
            if (nativeConsumeSettingsDirty()) saveSettings(nativeGetSettings());
            handler.postDelayed(this, 100);
        }
    };

    private void buildFontAtlas() {
        Bitmap bmp = Bitmap.createBitmap(FONT_W, FONT_H, Bitmap.Config.ARGB_8888);
        Canvas canvas = new Canvas(bmp);
        Paint p = new Paint(Paint.ANTI_ALIAS_FLAG);
        p.setColor(Color.WHITE);
        p.setTextSize(42f);
        fontAdv = new float[192];
        for (int w = 0; w < 2; w++) {
            p.setTypeface(Typeface.create("sans-serif", w == 1 ? Typeface.BOLD : Typeface.NORMAL));
            int base = w * 96;
            for (int c = 32; c <= 126; c++) {
                int idx = base + (c - 32);
                int col = idx % 16, row = idx / 16;
                String s = String.valueOf((char) c);
                canvas.drawText(s, col * 64f + 6f, row * 64f + 46f, p);
                fontAdv[idx] = p.measureText(s);
            }
        }
        int[] argb = new int[FONT_W * FONT_H];
        bmp.getPixels(argb, 0, FONT_W, 0, 0, FONT_W, FONT_H);
        fontPixels = new byte[argb.length];
        for (int i = 0; i < argb.length; i++) fontPixels[i] = (byte) ((argb[i] >>> 24) & 0xFF);
        bmp.recycle();
    }

    private int[] loadSettings() {
        SharedPreferences sp = getSharedPreferences(PREF, MODE_PRIVATE);
        int[] def = {1, 3, 1, 1, 1, 1, 0, 1};
        int[] out = new int[8];
        for (int i = 0; i < 8; i++) out[i] = sp.getInt(KEYS[i], def[i]);
        return out;
    }

    private void saveSettings(int[] s) {
        if (s == null || s.length < 8) return;
        SharedPreferences.Editor ed = getSharedPreferences(PREF, MODE_PRIVATE).edit();
        for (int i = 0; i < 8; i++) ed.putInt(KEYS[i], s[i]);
        ed.apply();
    }

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        ts64InitModStorage();
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_LAYOUT_NO_LIMITS);
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.P) {
            WindowManager.LayoutParams lp = getWindow().getAttributes();
            lp.layoutInDisplayCutoutMode = Build.VERSION.SDK_INT >= Build.VERSION_CODES.R
                ? WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_ALWAYS
                : WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
            getWindow().setAttributes(lp);
        }
        buildFontAtlas();
        final int[] saved = loadSettings();

        glView = new GLSurfaceView(this);
        glView.setEGLContextClientVersion(3);
        glView.setEGLConfigChooser(8, 8, 8, 8, 24, 0);
        glView.setPreserveEGLContextOnPause(true);
        glView.setRenderer(new GLSurfaceView.Renderer() {
            @Override public void onSurfaceCreated(GL10 gl, EGLConfig c) {
                nativeInit();
                nativeApplySettings(saved);
                nativeUploadFont(fontPixels, FONT_W, FONT_H, fontAdv);
            }
            @Override public void onSurfaceChanged(GL10 gl, int w, int h) { nativeResize(w, h); }
            @Override public void onDrawFrame(GL10 gl) { nativeRender(); }
        });
        glView.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        glView.setOnTouchListener((v, e) -> {
            final int action = e.getActionMasked(), aIdx = e.getActionIndex(), count = e.getPointerCount();
            final int[] ids = new int[count]; final float[] xs = new float[count], ys = new float[count];
            for (int i = 0; i < count; i++) { ids[i] = e.getPointerId(i); xs[i] = e.getX(i); ys[i] = e.getY(i); }
            glView.queueEvent(() -> nativeTouch(action, aIdx, count, ids, xs, ys));
            return true;
        });
        setContentView(glView);
        hideSystemUI();
    }

    @Override public void onBackPressed() { if (!nativeBackPressed()) super.onBackPressed(); }
    @Override protected void onResume() { super.onResume(); TrainzAudio.setPaused(false);
        if (android.os.Build.VERSION.SDK_INT >= 30 && android.os.Environment.isExternalStorageManager()) ts64MkModDirs(); glView.onResume(); hideSystemUI(); handler.post(tickTask); }
    @Override protected void onPause() { handler.removeCallbacks(tickTask); TrainzAudio.setPaused(true); glView.onPause(); super.onPause(); }
    @Override public void onWindowFocusChanged(boolean f) { super.onWindowFocusChanged(f); if (f) hideSystemUI(); }

    private void hideSystemUI() {
        View d = getWindow().getDecorView();
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            getWindow().setDecorFitsSystemWindows(false);
            WindowInsetsController c = d.getWindowInsetsController();
            if (c != null) {
                c.hide(WindowInsets.Type.statusBars() | WindowInsets.Type.navigationBars());
                c.setSystemBarsBehavior(WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE);
            }
        } else {
            d.setSystemUiVisibility(View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY | View.SYSTEM_UI_FLAG_FULLSCREEN
                | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN);
        }
    }

    private void playHorn() {
        if (hornBusy) return; hornBusy = true;
        new Thread(() -> {
            try {
                int sr = 22050, n = (int) (sr * 0.55f); short[] pcm = new short[n];
                for (int i = 0; i < n; i++) {
                    double t = i / (double) sr, env = Math.min(1.0, i / 900.0) * Math.min(1.0, (n - i) / 2200.0);
                    pcm[i] = (short) ((0.52 * Math.sin(2 * Math.PI * 277.18 * t) + 0.48 * Math.sin(2 * Math.PI * 349.23 * t)) * env * 14000.0);
                }
                AudioTrack at = new AudioTrack.Builder()
                    .setAudioAttributes(new AudioAttributes.Builder().setUsage(AudioAttributes.USAGE_GAME).setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION).build())
                    .setAudioFormat(new AudioFormat.Builder().setEncoding(AudioFormat.ENCODING_PCM_16BIT).setSampleRate(sr).setChannelMask(AudioFormat.CHANNEL_OUT_MONO).build())
                    .setBufferSizeInBytes(Math.max(n * 2, AudioTrack.getMinBufferSize(sr, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT)))
                    .setTransferMode(AudioTrack.MODE_STATIC).build();
                at.write(pcm, 0, n); at.play(); Thread.sleep(600); at.stop(); at.release();
            } catch (Throwable ignored) {}
            hornBusy = false;
        }).start();
    }

    private static native void nativeInit();
    private static native void nativeResize(int width, int height);
    private static native void nativeRender();
    private static native void nativeSetClock(int h, int m);
    private static native boolean nativeConsumeHorn();
    private static native boolean nativeConsumeSettingsDirty();
    private static native int[] nativeGetSettings();
    private static native void nativeApplySettings(int[] s);
    private static native void nativeUploadFont(byte[] pixels, int w, int h, float[] advances);
    private static native void nativeTouch(int action, int aIdx, int count, int[] ids, float[] xs, float[] ys);
    private static native boolean nativeBackPressed();

    private void ts64InitModStorage() {
        try {
            if (android.os.Build.VERSION.SDK_INT >= 30) {
                if (android.os.Environment.isExternalStorageManager()) {
                    ts64MkModDirs();
                } else {
                    android.content.SharedPreferences sp = getSharedPreferences("ts64", MODE_PRIVATE);
                    if (!sp.getBoolean("asked_all_files", false)) {
                        sp.edit().putBoolean("asked_all_files", true).apply();
                        try {
                            startActivity(new android.content.Intent(
                                android.provider.Settings.ACTION_MANAGE_APP_ALL_FILES_ACCESS_PERMISSION,
                                android.net.Uri.parse("package:" + getPackageName())));
                        } catch (Throwable t) {
                            startActivity(new android.content.Intent(
                                android.provider.Settings.ACTION_MANAGE_ALL_FILES_ACCESS_PERMISSION));
                        }
                    }
                }
            } else if (android.os.Build.VERSION.SDK_INT >= 23) {
                if (checkSelfPermission(android.Manifest.permission.READ_EXTERNAL_STORAGE)
                        != android.content.pm.PackageManager.PERMISSION_GRANTED) {
                    requestPermissions(new String[]{
                        android.Manifest.permission.READ_EXTERNAL_STORAGE,
                        android.Manifest.permission.WRITE_EXTERNAL_STORAGE
                    }, 77);
                } else ts64MkModDirs();
            } else ts64MkModDirs();
        } catch (Throwable ignored) {}
    }
    private void ts64MkModDirs() {
        try {
            java.io.File base = new java.io.File(android.os.Environment.getExternalStorageDirectory(), "TrainSim64");
            new java.io.File(base, "trains").mkdirs();
            new java.io.File(base, "routes").mkdirs();
        } catch (Throwable ignored) {}
    }

    public static byte[] decodeTexRgba(String path, int maxDim) {
        try {
            android.graphics.BitmapFactory.Options o = new android.graphics.BitmapFactory.Options();
            o.inJustDecodeBounds = true; android.graphics.BitmapFactory.decodeFile(path, o);
            if (o.outWidth <= 0 || o.outHeight <= 0) return null;
            int s = 1, mx = Math.max(o.outWidth, o.outHeight);
            while (mx / s > maxDim) s *= 2;
            o.inJustDecodeBounds = false; o.inSampleSize = s; o.inPreferredConfig = Bitmap.Config.ARGB_8888;
            Bitmap b = android.graphics.BitmapFactory.decodeFile(path, o);
            if (b == null) return null;
            int w = b.getWidth(), h = b.getHeight();
            if (Math.max(w, h) > maxDim) {
                float sc = (float) maxDim / Math.max(w, h);
                int nw = Math.max(1, Math.round(w * sc)), nh = Math.max(1, Math.round(h * sc));
                Bitmap sb = Bitmap.createScaledBitmap(b, nw, nh, true);
                if (sb != b) b.recycle();
                b = sb; w = nw; h = nh;
            }
            int[] px = new int[w * h]; b.getPixels(px, 0, w, 0, 0, w, h); b.recycle();
            byte[] out = new byte[8 + w * h * 4];
            for (int k = 0; k < 4; ++k) { out[k] = (byte)((w >> (8*k)) & 255); out[k+4] = (byte)((h >> (8*k)) & 255); }
            for (int i = 0, p = 8; i < px.length; ++i, p += 4) {
                int c = px[i]; out[p]=(byte)((c>>16)&255); out[p+1]=(byte)((c>>8)&255); out[p+2]=(byte)(c&255); out[p+3]=(byte)((c>>24)&255);
            }
            return out;
        } catch (Throwable t) { return null; }
    }
}
