package dev.trainsim64;

import android.app.Activity;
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

    private GLSurfaceView glView;
    private final Handler handler = new Handler(Looper.getMainLooper());
    private volatile boolean hornBusy = false;

    private final Runnable tickTask = new Runnable() {
        @Override
        public void run() {
            Calendar cal = Calendar.getInstance();
            nativeSetClock(cal.get(Calendar.HOUR_OF_DAY), cal.get(Calendar.MINUTE));
            if (nativeConsumeHorn()) playHorn();
            handler.postDelayed(this, 80);
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_LAYOUT_NO_LIMITS);
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.P) {
            WindowManager.LayoutParams lp = getWindow().getAttributes();
            lp.layoutInDisplayCutoutMode = Build.VERSION.SDK_INT >= Build.VERSION_CODES.R
                ? WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_ALWAYS
                : WindowManager.LayoutParams.LAYOUT_IN_DISPLAY_CUTOUT_MODE_SHORT_EDGES;
            getWindow().setAttributes(lp);
        }

        glView = new GLSurfaceView(this);
        glView.setEGLContextClientVersion(3);
        glView.setEGLConfigChooser(8, 8, 8, 8, 24, 0);
        glView.setRenderer(new GLSurfaceView.Renderer() {
            @Override public void onSurfaceCreated(GL10 gl, EGLConfig c) { nativeInit(); }
            @Override public void onSurfaceChanged(GL10 gl, int w, int h) { nativeResize(w, h); }
            @Override public void onDrawFrame(GL10 gl) { nativeRender(); }
        });
        glView.setRenderMode(GLSurfaceView.RENDERMODE_CONTINUOUSLY);
        glView.setOnTouchListener((v, e) -> {
            final int action = e.getActionMasked();
            final int actionIdx = e.getActionIndex();
            final int count = e.getPointerCount();
            final int[] ids = new int[count];
            final float[] xs = new float[count];
            final float[] ys = new float[count];
            for (int i = 0; i < count; i++) {
                ids[i] = e.getPointerId(i);
                xs[i] = e.getX(i);
                ys[i] = e.getY(i);
            }
            glView.queueEvent(() -> nativeTouch(action, actionIdx, count, ids, xs, ys));
            return true;
        });

        setContentView(glView);
        hideSystemUI();
    }

    @Override protected void onResume() { super.onResume(); glView.onResume(); hideSystemUI(); handler.post(tickTask); }
    @Override protected void onPause() { handler.removeCallbacks(tickTask); glView.onPause(); super.onPause(); }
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
        if (hornBusy) return;
        hornBusy = true;
        new Thread(() -> {
            try {
                int sr = 22050, n = (int) (sr * 0.55f);
                short[] pcm = new short[n];
                for (int i = 0; i < n; i++) {
                    double t = i / (double) sr;
                    double env = Math.min(1.0, i / 900.0) * Math.min(1.0, (n - i) / 2200.0);
                    double s = 0.52 * Math.sin(2 * Math.PI * 277.18 * t) + 0.48 * Math.sin(2 * Math.PI * 349.23 * t);
                    pcm[i] = (short) (s * env * 14000.0);
                }
                AudioTrack at = new AudioTrack.Builder()
                    .setAudioAttributes(new AudioAttributes.Builder()
                        .setUsage(AudioAttributes.USAGE_GAME).setContentType(AudioAttributes.CONTENT_TYPE_SONIFICATION).build())
                    .setAudioFormat(new AudioFormat.Builder()
                        .setEncoding(AudioFormat.ENCODING_PCM_16BIT).setSampleRate(sr)
                        .setChannelMask(AudioFormat.CHANNEL_OUT_MONO).build())
                    .setBufferSizeInBytes(Math.max(n * 2, AudioTrack.getMinBufferSize(sr, AudioFormat.CHANNEL_OUT_MONO, AudioFormat.ENCODING_PCM_16BIT)))
                    .setTransferMode(AudioTrack.MODE_STATIC).build();
                at.write(pcm, 0, n); at.play();
                Thread.sleep(600);
                at.stop(); at.release();
            } catch (Throwable ignored) {}
            hornBusy = false;
        }).start();
    }

    private static native void nativeInit();
    private static native void nativeResize(int width, int height);
    private static native void nativeRender();
    private static native void nativeSetClock(int h, int m);
    private static native boolean nativeConsumeHorn();
    private static native void nativeTouch(int action, int actionIdx, int count, int[] ids, float[] xs, float[] ys);
}
