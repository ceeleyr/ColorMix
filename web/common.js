// Shared helpers for ColorMix pages (generator + scanner).
// No volume: the ESP32 runs closed-loop (color sensor + one PI loop per pump) until the target color is reached.

const ColorMix = (() => {
  const clamp = (v) => Math.max(0, Math.min(255, Math.round(Number(v) || 0)));

  const rgbToHex = (r, g, b) =>
    "#" + [r, g, b].map((v) => clamp(v).toString(16).padStart(2, "0")).join("").toUpperCase();

  const hexToRgb = (hex) => {
    const m = /^#?([0-9a-f]{6})$/i.exec(hex.trim());
    if (!m) return null;
    const n = parseInt(m[1], 16);
    return { r: (n >> 16) & 255, g: (n >> 8) & 255, b: n & 255 };
  };

  // RGB -> rough share (%) of base paints Red, Green, Blue, proportional to R:G:B.
  // Display only; the ESP32 decides the real amounts from its color sensor.
  // RGB(0,0,0) has no ratio, so it shows equal parts.
  const computeRatio = (r, g, b) => {
    let sum = r + g + b;
    const parts = sum > 0 ? { red: r, green: g, blue: b } : { red: 1, green: 1, blue: 1 };
    if (sum === 0) sum = 3;
    const ratio = {};
    for (const key in parts) ratio[key] = Math.round((parts[key] / sum) * 100);
    return ratio;
  };

  // Validates the JSON object stored in the QR code. Returns error string or null.
  const validateOrder = (o) => {
    if (!o || typeof o !== "object") return "Bukan objek JSON";
    if (o.v !== 1) return "Versi format tidak dikenal (v harus 1)";
    if (typeof o.id !== "string" || !o.id) return "Field 'id' kosong";
    for (const k of ["r", "g", "b"]) {
      if (!Number.isInteger(o[k]) || o[k] < 0 || o[k] > 255) return `Nilai '${k}' harus integer 0-255`;
    }
    return null;
  };

  const PIGMENTS = [
    { key: "red", name: "Merah", color: "#E53935" },
    { key: "green", name: "Hijau", color: "#43A047" },
    { key: "blue", name: "Biru", color: "#1E88E5" },
  ];

  const renderMix = (el, ratio) => {
    const total = Object.values(ratio).reduce((a, b) => a + b, 0) || 1;
    el.innerHTML =
      `<div class="mix-bar">` +
      PIGMENTS.map((p) => `<div style="width:${(ratio[p.key] / total) * 100}%;background:${p.color}"></div>`).join("") +
      `</div><div class="mix-legend">` +
      PIGMENTS.map((p) => `<span><i style="background:${p.color}"></i>${p.name} ${ratio[p.key]}%</span>`).join("") +
      `</div>`;
  };

  return { clamp, rgbToHex, hexToRgb, computeRatio, validateOrder, renderMix, PIGMENTS };
})();
