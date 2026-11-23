package com.viro.openxrtest;

import android.app.Activity;
import android.content.pm.PackageManager;
import android.graphics.Color;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.util.Log;
import android.widget.TextView;
import com.viro.core.*;
import org.json.*;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Isolated, unsaved physical-marker smoke test. Does not load/query a room model. */
public class SpatialRaycastActivity extends Activity {
    private ViroViewOpenXR view;
    private Scene scene;
    private Text status;
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final Map<Integer, Node> reticles = new HashMap<>();
    private final List<Node> markers = new ArrayList<>();
    private long epoch = -1, lastClick = 0, lastLog = 0;
    private boolean resumed = false;
    private String lastStatus = "", placementStatus = "Press trigger or pinch to place";
    private final Runnable poll = new Runnable() {
        public void run() {
            if (!resumed || view == null || scene == null) return;
            try {
                String summary = "";
                for (int source : new int[]{1,4,0}) {
                    JSONObject hit = new JSONObject(view.getEnvironmentRaycastSnapshot(source));
                    long next = hit.optLong("epoch", -1);
                    if (next != epoch) { clearMarkers(); epoch = next; }
                    Node reticle = reticles.get(source);
                    boolean valid = isPlaceable(hit);
                    reticle.setVisible(valid);
                    if (valid) reticle.setPosition(position(hit));
                    if (source != 0) summary += (source == 1 ? "Right: " : "Left: ") + hit.optString("state") + " / " + hit.optString("status") + "\n";
                    if (source == 0) summary += "Head: " + hit.optString("status") + " · " + markers.size() + " markers\n" + placementStatus;
                }
                if (!summary.equals(lastStatus)) {
                    status.setText("Surface test · no room setup\n" + summary + "\nPoint + trigger/pinch to mark. A: undo. X: clear.");
                    if (System.currentTimeMillis() - lastLog > 1000) {
                        Log.i("SurfaceTest", summary.replace('\n',' ')); lastLog = System.currentTimeMillis();
                    }
                    lastStatus = summary;
                }
            } catch (Exception e) { Log.e("SurfaceTest", "snapshot", e); }
            ui.postDelayed(this, 75);
        }
    };
    @Override public void onCreate(Bundle b) {
        super.onCreate(b);
        List<String> missing = new ArrayList<>();
        for (String p : new String[]{"com.oculus.permission.USE_SCENE", "horizonos.permission.USE_ANCHOR_API"})
            if (checkSelfPermission(p) != PackageManager.PERMISSION_GRANTED) missing.add(p);
        if (!missing.isEmpty()) {
            TextView prompt = new TextView(this); prompt.setText("Allow Spatial Data to test live surface placement. No Space Setup needed."); setContentView(prompt);
            requestPermissions(missing.toArray(new String[0]), 71);
        } else startVR();
    }
    @Override public void onRequestPermissionsResult(int r, String[] p, int[] grants) {
        super.onRequestPermissionsResult(r,p,grants);
        if (r == 71) startVR(); // Runtime capability/error remains visible even on denial.
    }
    private void startVR() {
        RendererConfiguration config = new RendererConfiguration();
        config.setHDREnabled(false); config.setPBREnabled(false); config.setBloomEnabled(false); config.setShadowsEnabled(false);
        view = new ViroViewOpenXR(this, new ViroViewOpenXR.StartupListener() {
            public void onSuccess() { runOnUiThread(() -> loadScene()); }
            public void onFailure(ViroViewOpenXR.StartupError e, String message) { Log.e("SurfaceTest", message); }
        }, config);
        setContentView(view);
        view.setPassthroughEnabled(true); view.setHandTrackingEnabled(true);
        if (resumed) view.onActivityResumed(this);
    }
    private Node dot(float radius, int color) {
        Material material = new Material(); material.setDiffuseColor(color); material.setLightingModel(Material.LightingModel.CONSTANT);
        Sphere sphere = new Sphere(radius); sphere.setMaterials(Collections.singletonList(material));
        Node node = new Node(); node.setGeometry(sphere); node.setIgnoreEventHandling(true); return node;
    }
    private void loadScene() {
        scene = new Scene(); // Deliberately no ARScene/plane listeners or saved room geometry.
        for (int source : new int[]{1,4,0}) {
            Node n = dot(source == 0 ? .008f : .018f, source == 1 ? Color.GREEN : source == 4 ? Color.CYAN : Color.WHITE);
            n.setVisible(false); reticles.put(source,n); scene.getRootNode().addChildNode(n);
        }
        status = new Text(view.getViroContext(), "Starting surface raycaster…", 24f, 7f);
        status.setFontSize(64); status.setColor(Color.WHITE);
        Node label = new Node(); label.setGeometry(status); label.setScale(new Vector(.05f,.05f,.05f)); label.setPosition(new Vector(0,.2f,-1.5f)); label.setIgnoreEventHandling(true);
        scene.getRootNode().addChildNode(label);
        view.setScene(scene);
        view.configureEnvironmentRaycast(true, 5f, 20f);
        view.getController().setClickListener(new ClickListener() {
            // Completed clicks require a virtual node. Physical surfaces have none.
            public void onClick(int source, Node n, Vector location) {}
            public void onClickState(int source, Node n, ClickState s, Vector location) {
                if (s != ClickState.CLICK_DOWN) return;
                Log.i("SurfaceTest", "PRESS source=" + source + " virtualTarget=" + (n != null));
                runOnUiThread(() -> {
                    // Do not turn a click on an interactive virtual control into a marker.
                    if (n != null) { placementStatus = "Control selected"; return; }
                    select(source);
                });
            }
        });
        ui.removeCallbacks(poll); if (resumed) ui.post(poll);
    }
    private boolean isPlaceable(JSONObject hit) {
        String result = hit.optString("status");
        return ("hit".equals(result) || "hit_position_only".equals(result)) && hit.has("position");
    }
    private Vector position(JSONObject hit) throws JSONException {
        JSONArray p = hit.getJSONArray("position"); return new Vector(p.getDouble(0),p.getDouble(1),p.getDouble(2));
    }
    private void select(int source) {
        if (!resumed || scene == null) return;
        if (source != 1 && source != 4 && source != 5 && source != 6) return;
        if (System.currentTimeMillis()-lastClick < 250) return;
        lastClick = System.currentTimeMillis();
        if (source == 5) {
            if (!markers.isEmpty()) {
                Node n = markers.remove(markers.size()-1); n.removeFromParentNode();
                placementStatus = "Last marker removed";
            } else placementStatus = "No markers to undo";
            return;
        }
        if (source == 6) { clearMarkers(); placementStatus = "Markers cleared"; return; }
        if (markers.size() >= 50) { placementStatus = "50-marker limit — clear or undo first"; return; }
        try {
            JSONObject hit = new JSONObject(view.getEnvironmentRaycastSnapshot(source));
            if (!isPlaceable(hit)) {
                placementStatus = "Not placed: " + hit.optString("status");
                Log.i("SurfaceTest", "REJECTED source=" + source + " status=" + hit.optString("status"));
                return;
            }
            if (hit.optLong("epoch",-1) != epoch) {
                clearMarkers(); epoch = hit.optLong("epoch",-1);
                placementStatus = "Tracking changed — aim and press again";
                return;
            }
            Node n = dot(.025f,Color.rgb(210,180,255));
            n.setPosition(position(hit)); scene.getRootNode().addChildNode(n); markers.add(n);
            placementStatus = "Placed marker " + markers.size();
            Log.i("SurfaceTest", "PLACED source="+source+" "+hit);
        } catch (Exception e) {
            placementStatus = "Placement failed — see debug log";
            Log.e("SurfaceTest", "placement",e);
        }
    }
    private void clearMarkers() { for (Node n : markers) n.removeFromParentNode(); markers.clear(); }
    @Override protected void onResume() { super.onResume(); resumed=true; if(view!=null)view.onActivityResumed(this); ui.removeCallbacks(poll);ui.post(poll); }
    @Override protected void onPause() { resumed=false;ui.removeCallbacks(poll);if(view!=null)view.onActivityPaused(this);super.onPause(); }
    @Override protected void onStart() { super.onStart();if(view!=null)view.onActivityStarted(this); }
    @Override protected void onStop() { if(view!=null)view.onActivityStopped(this);super.onStop(); }
    @Override protected void onDestroy() { ui.removeCallbacks(poll);if(view!=null)view.onActivityDestroyed(this);super.onDestroy(); }
}
