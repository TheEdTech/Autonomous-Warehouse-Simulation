package com.warehousecontrol.forklift;

import android.app.Activity;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.text.InputType;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.view.WindowInsets;
import android.view.inputmethod.InputMethodManager;
import android.webkit.CookieManager;
import android.webkit.HttpAuthHandler;
import android.webkit.WebResourceError;
import android.webkit.WebResourceRequest;
import android.webkit.WebResourceResponse;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.Button;
import android.widget.EditText;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.io.ByteArrayInputStream;
import java.util.Collections;

public final class MainActivity extends Activity {
    private static final int INK = Color.rgb(27, 37, 32);
    private static final int DARK = Color.rgb(30, 42, 36);
    private static final int GREEN = Color.rgb(25, 91, 55);
    private static final int CANVAS = Color.rgb(237, 240, 237);
    private static final int ERROR = Color.rgb(145, 45, 32);
    private static final String PREF_ADDRESS = "relay_url";
    private static final String REALM = "Warehouse Control";

    private final Handler handler = new Handler(Looper.getMainLooper());
    private SharedPreferences preferences;
    private WebView browser;

    @Override
    protected void onCreate(Bundle state) {
        super.onCreate(state);
        if (Build.VERSION.SDK_INT >= 30) getWindow().setDecorFitsSystemWindows(false);
        preferences = getPreferences(MODE_PRIVATE);
        showConnection(null);
    }

    private int dp(float amount) {
        return Math.round(amount * getResources().getDisplayMetrics().density);
    }

    private LinearLayout column(int background) {
        LinearLayout view = new LinearLayout(this);
        view.setOrientation(LinearLayout.VERTICAL);
        view.setBackgroundColor(background);
        return view;
    }

    private TextView text(String value, int sp, int color, boolean bold) {
        TextView view = new TextView(this);
        view.setText(value);
        view.setTextSize(sp);
        view.setTextColor(color);
        if (bold) view.setTypeface(Typeface.DEFAULT, Typeface.BOLD);
        return view;
    }

    private Button button(String title, int background, int foreground) {
        Button view = new Button(this);
        view.setText(title);
        view.setAllCaps(false);
        view.setTextColor(foreground);
        view.setTextSize(16);
        view.setMinHeight(dp(48));
        view.setPadding(dp(12), 0, dp(12), 0);
        GradientDrawable shape = new GradientDrawable();
        shape.setColor(background);
        shape.setCornerRadius(dp(8));
        view.setBackground(shape);
        return view;
    }

    private void setScreen(LinearLayout screen) {
        if (Build.VERSION.SDK_INT >= 30) {
            screen.setOnApplyWindowInsetsListener((view, insets) -> {
                android.graphics.Insets bars = insets.getInsets(
                        WindowInsets.Type.systemBars() | WindowInsets.Type.displayCutout() | WindowInsets.Type.ime());
                view.setPadding(bars.left, bars.top, bars.right, bars.bottom);
                return WindowInsets.CONSUMED;
            });
        }
        setContentView(screen);
        screen.requestApplyInsets();
    }

    private void addSection(LinearLayout parent, View child, int top) {
        LinearLayout.LayoutParams params = new LinearLayout.LayoutParams(-1, -2);
        params.topMargin = dp(top);
        parent.addView(child, params);
    }

    private void showConnection(String failure) {
        closeBrowser();
        LinearLayout screen = column(DARK);
        TextView title = text("Warehouse Control", 22, Color.WHITE, true);
        title.setPadding(dp(22), dp(14), dp(22), dp(14));
        screen.addView(title);

        ScrollView scroll = new ScrollView(this);
        scroll.setFillViewport(true);
        LinearLayout form = column(CANVAS);
        form.setPadding(dp(22), dp(24), dp(22), dp(24));
        scroll.addView(form);
        screen.addView(scroll, new LinearLayout.LayoutParams(-1, 0, 1));

        addSection(form, text("Connect to your PC", 25, INK, true), 0);
        addSection(form, text("Use the phone URL and temporary password printed by the Windows relay. Keep your phone and PC on the same trusted Wi-Fi.", 16, INK, false), 9);
        EditText address = new EditText(this);
        address.setSingleLine(true);
        address.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_URI);
        address.setHint("192.168.1.20:8766");
        address.setText(preferences.getString(PREF_ADDRESS, ""));
        addField(form, "PC address", address);

        EditText password = new EditText(this);
        password.setSingleLine(true);
        password.setImportantForAutofill(View.IMPORTANT_FOR_AUTOFILL_NO);
        password.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_PASSWORD);
        password.setHint("Temporary password");
        addField(form, "Relay password", password);

        TextView message = text(failure == null ? "" : failure, 14, ERROR, false);
        message.setAccessibilityLiveRegion(View.ACCESSIBILITY_LIVE_REGION_POLITE);
        message.setVisibility(failure == null ? View.GONE : View.VISIBLE);
        addSection(form, message, 8);

        Button connect = button("Connect", GREEN, Color.WHITE);
        addSection(form, connect, 17);
        connect.setOnClickListener(v -> {
            RelayAddress relay;
            try {
                relay = RelayAddress.parse(address.getText().toString());
            } catch (IllegalArgumentException invalid) {
                showError(message, "Enter the private Wi-Fi address printed by the Windows relay.");
                return;
            }
            String code = password.getText().toString().trim();
            if (!code.matches("[A-Za-z0-9_-]{12,64}")) {
                showError(message, "Enter the temporary password shown in PowerShell.");
                return;
            }
            preferences.edit().putString(PREF_ADDRESS, relay.url()).apply();
            InputMethodManager input = (InputMethodManager) getSystemService(INPUT_METHOD_SERVICE);
            input.hideSoftInputFromWindow(password.getWindowToken(), 0);
            openDashboard(relay, code);
        });
        form.setFocusableInTouchMode(true);
        setScreen(screen);
        form.requestFocus();
    }

    private void addField(LinearLayout form, String name, EditText field) {
        TextView label = text(name, 15, INK, true);
        field.setId(View.generateViewId());
        label.setLabelFor(field.getId());
        addSection(form, label, 19);
        addSection(form, field, 3);
    }

    private void showError(TextView field, String message) {
        field.setText(message);
        field.setVisibility(View.VISIBLE);
    }

    private void openDashboard(RelayAddress relay, String code) {
        LinearLayout screen = column(DARK);
        LinearLayout toolbar = new LinearLayout(this);
        toolbar.setGravity(Gravity.CENTER_VERTICAL);
        toolbar.setPadding(dp(14), dp(4), dp(10), dp(4));
        TextView status = text("Connecting…", 15, Color.WHITE, true);
        status.setAccessibilityLiveRegion(View.ACCESSIBILITY_LIVE_REGION_POLITE);
        toolbar.addView(status, new LinearLayout.LayoutParams(0, -2, 1));
        Button change = button("Connection", DARK, Color.WHITE);
        change.setOnClickListener(v -> showConnection(null));
        toolbar.addView(change);
        screen.addView(toolbar);

        WebView view = new WebView(this);
        browser = view;
        view.setBackgroundColor(CANVAS);
        WebSettings settings = view.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setAllowFileAccess(false);
        settings.setAllowContentAccess(false);
        settings.setMixedContentMode(WebSettings.MIXED_CONTENT_NEVER_ALLOW);
        settings.setSupportMultipleWindows(false);
        settings.setJavaScriptCanOpenWindowsAutomatically(false);
        CookieManager.getInstance().setAcceptCookie(false);
        view.setWebViewClient(new DashboardClient(relay, code, status));
        screen.addView(view, new LinearLayout.LayoutParams(-1, 0, 1));
        setScreen(screen);
        view.loadUrl(relay.url());
    }

    private final class DashboardClient extends WebViewClient {
        private final RelayAddress relay;
        private final TextView status;
        private String pendingCode;
        private boolean loaded;

        DashboardClient(RelayAddress relay, String code, TextView status) {
            this.relay = relay;
            this.status = status;
            pendingCode = code;
        }

        private boolean onRelay(Uri uri) {
            return "http".equals(uri.getScheme()) && relay.host.equals(uri.getHost())
                    && relay.port == uri.getPort() && uri.getUserInfo() == null;
        }

        @Override
        public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
            return !request.isForMainFrame() || !onRelay(request.getUrl());
        }

        @Override
        public WebResourceResponse shouldInterceptRequest(WebView view, WebResourceRequest request) {
            Uri uri = request.getUrl();
            if (onRelay(uri) || ("blob".equals(uri.getScheme())
                    && onRelay(Uri.parse(uri.getSchemeSpecificPart())))) {
                return null;
            }
            return new WebResourceResponse("text/plain", "UTF-8", 403, "Blocked",
                    Collections.emptyMap(), new ByteArrayInputStream(new byte[0]));
        }

        @Override
        public void onReceivedHttpAuthRequest(WebView view, HttpAuthHandler auth, String host, String realm) {
            if (view != browser || !REALM.equals(realm)
                    || !(relay.host.equals(host) || relay.authority().equals(host))) {
                auth.cancel();
                return;
            }
            if (pendingCode == null) {
                auth.cancel();
                fail(view, "The relay requires a fresh login. Use the current password from PowerShell.");
                return;
            }
            String code = pendingCode;
            pendingCode = null;
            auth.proceed("forklift", code);
        }

        @Override
        public void onPageStarted(WebView view, String url, android.graphics.Bitmap favicon) {
            if (loaded) return;
            handler.postDelayed(() -> {
                if (!loaded) fail(view, "Connection timed out. Check Wi-Fi and keep the Windows relay running.");
            }, 10000);
        }

        @Override
        public void onPageFinished(WebView view, String url) {
            if (view == browser && onRelay(Uri.parse(url))) {
                loaded = true;
                status.setText(relay.authority());
            }
        }

        @Override
        public void onReceivedError(WebView view, WebResourceRequest request, WebResourceError error) {
            if (request.isForMainFrame()) {
                fail(view, "Could not connect. Check the PC address, Wi-Fi, and Windows relay.");
            }
        }

        @Override
        public void onReceivedHttpError(WebView view, WebResourceRequest request, WebResourceResponse response) {
            if (request.isForMainFrame()) {
                String message = response.getStatusCode() == 502
                        ? "Start the warehouse dashboard in Ubuntu and try again."
                        : "Check the address and temporary relay password in PowerShell.";
                fail(view, message);
            }
        }

        private void fail(WebView view, String message) {
            handler.post(() -> {
                if (view == browser && !isFinishing()) showConnection(message);
            });
        }
    }

    private void closeBrowser() {
        if (browser == null) return;
        WebView view = browser;
        browser = null;
        view.stopLoading();
        if (view.getParent() instanceof ViewGroup) ((ViewGroup) view.getParent()).removeView(view);
        view.destroy();
    }

    @Override
    @SuppressWarnings("deprecation")
    public void onBackPressed() {
        if (browser == null) super.onBackPressed();
        else showConnection(null);
    }

    @Override
    protected void onDestroy() {
        handler.removeCallbacksAndMessages(null);
        closeBrowser();
        super.onDestroy();
    }
}
