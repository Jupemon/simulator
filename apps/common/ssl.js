import http from 'node:http';
import https from 'node:https';
import { readFile } from 'node:fs/promises';

/**
 * Create an HTTP or HTTPS server based on SSL env/config paths.
 *
 * - Both paths empty/undefined: HTTP, no file reads.
 * - One path set, other missing: HTTP, no file reads (incomplete config).
 * - Both set and readable: HTTPS.
 * - Both set but a file cannot be read: warning, HTTP fallback.
 *
 * @param {{ keyPath?: string, certPath?: string, handler: import('node:http').RequestListener, name?: string }} opts
 * @returns {Promise<{ server: http.Server | https.Server, protocol: 'http' | 'https', httpsEnabled: boolean }>}
 */
export async function createWebServer({ keyPath = '', certPath = '', handler, name = 'server' }) {
  const key = String(keyPath || '').trim();
  const cert = String(certPath || '').trim();

  if (!key || !cert) {
    if (key || cert) {
      console.warn(`[ssl] ${name}: SSL_KEY_PATH and SSL_CERT_PATH must both be set for HTTPS; starting with HTTP.`);
    }
    return { server: http.createServer(handler), protocol: 'http', httpsEnabled: false };
  }

  try {
    const [keyData, certData] = await Promise.all([readFile(key), readFile(cert)]);
    return {
      server: https.createServer({ key: keyData, cert: certData }, handler),
      protocol: 'https',
      httpsEnabled: true,
    };
  } catch (error) {
    const reason = error && error.code ? `${error.code}: ${error.message}` : String(error?.message || error);
    console.warn(`[ssl] ${name}: HTTPS could not be configured (${reason}); falling back to HTTP.`);
    return { server: http.createServer(handler), protocol: 'http', httpsEnabled: false };
  }
}
