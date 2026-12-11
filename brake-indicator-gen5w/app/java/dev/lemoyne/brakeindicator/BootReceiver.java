package dev.lemoyne.brakeindicator;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;

import hmgapi.client.HmgApi;

/**
 * Ensures {@link OverlayService} starts automatically on boot or live mod enablement
 * without requiring a root daemon process.
 */
public final class BootReceiver extends BroadcastReceiver {

    @Override
    public void onReceive(final Context context, final Intent intent) {
        if (context == null) return;
        final String action = intent != null ? intent.getAction() : "";
        final boolean usbMounted = intent != null && HmgApi.ACTION_USB_FOLDER.equals(action)
                && intent.getBooleanExtra(HmgApi.EXTRA_MOUNTED, true);
        final PendingResult pending = goAsync();
        Thread worker = new Thread("BrakeBootCheck") {
            @Override
            public void run() {
                try {
                    HmgApi api = HmgApi.connect().timeout(2000);
                    if (!api.available() || api.mod() != null) {
                        context.startService(new Intent(context, OverlayService.class));
                        if (usbMounted) {
                            BrakeEngine.getInstance(context).checkUsbProvisioningAsync();
                        }
                    }
                } catch (Throwable ignored) {
                } finally {
                    try {
                        pending.finish();
                    } catch (Throwable ignored) {}
                }
            }
        };
        worker.setDaemon(true);
        worker.start();
    }
}
