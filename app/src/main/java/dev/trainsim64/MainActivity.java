package dev.trainsim64;

import android.app.Activity;
import android.content.Context;
import android.opengl.GLSurfaceView;
import android.os.Build;
import android.os.Bundle;
import android.view.MotionEvent;
import android.view.View;
import android.view.WindowInsets;
import android.view.WindowInsetsController;

import javax.microedition.khronos.egl.EGLConfig;
import javax.microedition.khronos.opengles.GL10;

public class MainActivity extends Activity {

    static {
        System.loadLibrary("trainsim");
    }

    private TrainGLSurfaceView glView;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        glView = new TrainGLSurfaceView(this);
        setContentView(glView);
        hideSystemUI();
    }

    @Override
    protected void onResume() {
        super.onResume();
        glView.onResume();
        hideSystemUI();
    }

    @Override
    protected void onPause() {
        glView.onPause();
        super.onPause();
    }

    @Override
    public void onWindowFocusChanged(boolean hasFocus) {
        super.onWindowFocusChanged(hasFocus);
        if (hasFocus) {
            hideSystemUI();
        }
    }

    private void hideSystemUI() {
        View decor = getWindow().getDecorView();
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            WindowInsetsController controller = decor.getWindowInsetsController();
            if (controller != null) {
                controller.hide(WindowInsets.Type.statusBars() | WindowInsets.Type.navigationBars());
                controller.setSystemBarsBehavior(
                    WindowInsetsController.BEHAVIOR_SHOW_TRANSIENT_BARS_BY_SWIPE
                );
            }
        } else {
            decor.setSystemUiVisibility(
                View.SYSTEM_UI_FLAG_IMMERSIVE_STICKY
                | View.SYSTEM_UI_FLAG_FULLSCREEN
                | View.SYSTEM_UI_FLAG_HIDE_NAVIGATION
                | View.SYSTEM_UI_FLAG_LAYOUT_STABLE
                | View.SYSTEM_UI_FLAG_LAYOUT_HIDE_NAVIGATION
                | View.SYSTEM_UI_FLAG_LAYOUT_FULLSCREEN
            );
        }
    }

    private static native void nativeInit();
    private static native void nativeResize(int width, int height);
    private static native void nativeRender();
    private static native void nativeDrag(float dx, float dy);
    private static native void nativeZoom(float delta);

    private static class TrainGLSurfaceView extends GLSurfaceView {
        private float lastX = 0f;
        private float lastY = 0f;
        private float lastPinchDist = -1f;
        private boolean dragging = false;

        TrainGLSurfaceView(Context context) {
            super(context);
            setEGLContextClientVersion(3);
            setEGLConfigChooser(8, 8, 8, 8, 24, 0);
            setRenderer(new Renderer() {
                @Override
                public void onSurfaceCreated(GL10 gl, EGLConfig config) {
                    nativeInit();
                }

                @Override
                public void onSurfaceChanged(GL10 gl, int width, int height) {
                    nativeResize(width, height);
                }

                @Override
                public void onDrawFrame(GL10 gl) {
                    nativeRender();
                }
            });
            setRenderMode(RENDERMODE_CONTINUOUSLY);
        }

        private float pinchDistance(MotionEvent e) {
            float dx = e.getX(0) - e.getX(1);
            float dy = e.getY(0) - e.getY(1);
            return (float) Math.sqrt(dx * dx + dy * dy);
        }

        @Override
        public boolean onTouchEvent(MotionEvent e) {
            int action = e.getActionMasked();
            int count = e.getPointerCount();

            if (action == MotionEvent.ACTION_POINTER_UP && count == 2) {
                int remain = (e.getActionIndex() == 0) ? 1 : 0;
                lastX = e.getX(remain);
                lastY = e.getY(remain);
                lastPinchDist = -1f;
                dragging = true;
                return true;
            }

            if (count >= 2) {
                float dist = pinchDistance(e);
                if (action == MotionEvent.ACTION_POINTER_DOWN || lastPinchDist < 0f) {
                    lastPinchDist = dist;
                } else if (action == MotionEvent.ACTION_MOVE) {
                    final float delta = lastPinchDist - dist;
                    lastPinchDist = dist;
                    queueEvent(() -> nativeZoom(delta));
                }
                dragging = false;
                return true;
            }

            lastPinchDist = -1f;
            if (action == MotionEvent.ACTION_DOWN) {
                lastX = e.getX();
                lastY = e.getY();
                dragging = true;
            } else if (action == MotionEvent.ACTION_MOVE && dragging) {
                final float dx = e.getX() - lastX;
                final float dy = e.getY() - lastY;
                lastX = e.getX();
                lastY = e.getY();
                queueEvent(() -> nativeDrag(dx, dy));
            } else if (action == MotionEvent.ACTION_UP || action == MotionEvent.ACTION_CANCEL) {
                dragging = false;
            }
            return true;
        }
    }
}
