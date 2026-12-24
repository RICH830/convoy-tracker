// Convoy Tracker offline support.
// - The app page: fresh from the network when there is signal, otherwise the saved copy.
// - Its libraries: saved on first use.
// - Vector map tiles, fonts, icons and elevation: saved as they are viewed or downloaded with "Offline map",
//   and served from the phone when there is no signal.

const APP = "app-v1", TILES = "tiles-v1";

self.addEventListener("install", (e) => {
  self.skipWaiting();
  e.waitUntil(caches.open(APP).then(c => c.addAll(["./", "./index.html"])).catch(() => {}));
});
self.addEventListener("activate", (e) => e.waitUntil(self.clients.claim()));

async function networkFirst(req, cacheName) {
  const c = await caches.open(cacheName);
  try {
    const r = await fetch(req);
    if (r.ok) c.put(req, r.clone());
    return r;
  } catch (err) {
    return (await c.match(req, { ignoreSearch: true })) || (await c.match("./index.html")) || Response.error();
  }
}

async function cacheFirst(req, cacheName) {
  const c = await caches.open(cacheName), hit = await c.match(req);
  if (hit) return hit;
  const r = await fetch(req);
  if (r.ok) c.put(req, r.clone());
  return r;
}

self.addEventListener("fetch", (e) => {
  const req = e.request;
  if (req.method !== "GET") return;
  const url = new URL(req.url);
  if (url.origin === self.location.origin) e.respondWith(networkFirst(req, APP));
  // The map style and tile index change now and then: use the network when we can.
  else if (url.hostname === "tiles.openfreemap.org" && /\/styles\/|\/planet$/.test(url.pathname)) e.respondWith(networkFirst(req, TILES));
  else if (url.hostname === "tiles.openfreemap.org") e.respondWith(cacheFirst(req, TILES));
  else if (url.hostname === "cdn.jsdelivr.net") e.respondWith(cacheFirst(req, APP));
  else if (url.hostname === "elevation-tiles-prod.s3.amazonaws.com") e.respondWith(cacheFirst(req, TILES));
});
