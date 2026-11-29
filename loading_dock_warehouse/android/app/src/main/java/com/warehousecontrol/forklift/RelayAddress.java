package com.warehousecontrol.forklift;

import java.net.URI;

final class RelayAddress {
    private static final int DEFAULT_PORT = 8766;
    final String host;
    final int port;

    private RelayAddress(String host, int port) {
        this.host = host;
        this.port = port;
    }

    static RelayAddress parse(String input) {
        String text = input.trim();
        URI uri = URI.create(text.contains("://") ? text : "http://" + text);
        String host = uri.getHost();
        if (!"http".equals(uri.getScheme()) || host == null || uri.getUserInfo() != null
                || uri.getRawQuery() != null || uri.getRawFragment() != null
                || !(uri.getRawPath().isEmpty() || "/".equals(uri.getRawPath()))
                || !isPrivateIPv4(host) || uri.getPort() == 0 || uri.getPort() > 65535) {
            throw new IllegalArgumentException("Use the private Wi-Fi address printed by the PC relay.");
        }
        return new RelayAddress(host, uri.getPort() == -1 ? DEFAULT_PORT : uri.getPort());
    }

    private static boolean isPrivateIPv4(String host) {
        String[] parts = host.split("\\.", -1);
        if (parts.length != 4) return false;
        int[] octets = new int[4];
        for (int i = 0; i < parts.length; i++) {
            if (!parts[i].matches("0|[1-9][0-9]{0,2}")) return false;
            octets[i] = Integer.parseInt(parts[i]);
            if (octets[i] > 255) return false;
        }
        return octets[0] == 10 || (octets[0] == 172 && octets[1] >= 16 && octets[1] <= 31)
                || (octets[0] == 192 && octets[1] == 168);
    }

    String authority() {
        return host + ":" + port;
    }

    String url() {
        return "http://" + authority() + "/";
    }
}
