// Read-only VLM Sidecar tab: 119-language searchable selector, live + 50-item history, and model unload.

export const VLM_LANGUAGES = [
  ["English", "英語"],
  ["French", "法語"],
  ["Portuguese", "葡萄牙語"],
  ["German", "德語"],
  ["Romanian", "羅馬尼亞語"],
  ["Swedish", "瑞典語"],
  ["Danish", "丹麥語"],
  ["Bulgarian", "保加利亞語"],
  ["Russian", "俄語"],
  ["Czech", "捷克語"],
  ["Greek", "希臘語"],
  ["Ukrainian", "烏克蘭語"],
  ["Spanish", "西班牙語"],
  ["Dutch", "荷蘭語"],
  ["Slovak", "斯洛伐克語"],
  ["Croatian", "克羅埃西亞語"],
  ["Polish", "波蘭語"],
  ["Lithuanian", "立陶宛語"],
  ["Norwegian Bokmål", "書面挪威語"],
  ["Norwegian Nynorsk", "新挪威語"],
  ["Persian", "波斯語"],
  ["Slovenian", "斯洛維尼亞語"],
  ["Gujarati", "古吉拉特語"],
  ["Latvian", "拉脫維亞語"],
  ["Italian", "義大利語"],
  ["Occitan", "奧克語"],
  ["Nepali", "尼泊爾語"],
  ["Marathi", "馬拉地語"],
  ["Belarusian", "白俄羅斯語"],
  ["Serbian", "塞爾維亞語"],
  ["Luxembourgish", "盧森堡語"],
  ["Venetian", "威尼斯語"],
  ["Assamese", "阿薩姆語"],
  ["Welsh", "威爾斯語"],
  ["Silesian", "西里西亞語"],
  ["Asturian", "阿斯圖里亞斯語"],
  ["Chhattisgarhi", "恰蒂斯加爾語"],
  ["Awadhi", "阿瓦德語"],
  ["Maithili", "邁蒂利語"],
  ["Bhojpuri", "博杰普爾語"],
  ["Sindhi", "信德語"],
  ["Irish", "愛爾蘭語"],
  ["Faroese", "法羅語"],
  ["Hindi", "印地語"],
  ["Punjabi", "旁遮普語"],
  ["Bengali", "孟加拉語"],
  ["Oriya", "奧里亞語"],
  ["Tajik", "塔吉克語"],
  ["Eastern Yiddish", "東意第緒語"],
  ["Lombard", "倫巴底語"],
  ["Ligurian", "利古里亞語"],
  ["Sicilian", "西西里語"],
  ["Friulian", "弗留利語"],
  ["Sardinian", "薩丁尼亞語"],
  ["Galician", "加利西亞語"],
  ["Catalan", "加泰隆尼亞語"],
  ["Icelandic", "冰島語"],
  ["Tosk Albanian", "托斯克阿爾巴尼亞語"],
  ["Limburgish", "林堡語"],
  ["Dari", "達里語"],
  ["Afrikaans", "南非荷蘭語"],
  ["Macedonian", "馬其頓語"],
  ["Sinhala", "僧伽羅語"],
  ["Urdu", "烏爾都語"],
  ["Magahi", "摩揭陀語"],
  ["Bosnian", "波士尼亞語"],
  ["Armenian", "亞美尼亞語"],
  ["Chinese - Simplified Chinese", "簡體中文"],
  ["Chinese - Traditional Chinese", "繁體中文"],
  ["Chinese - Cantonese", "粵語"],
  ["Burmese", "緬甸語"],
  ["Arabic - Standard", "現代標準阿拉伯語"],
  ["Arabic - Najdi", "納季德阿拉伯語"],
  ["Arabic - Levantine", "黎凡特阿拉伯語"],
  ["Arabic - Egyptian", "埃及阿拉伯語"],
  ["Arabic - Moroccan", "摩洛哥阿拉伯語"],
  ["Arabic - Mesopotamian", "美索不達米亞阿拉伯語"],
  ["Arabic - Ta'izzi-Adeni", "塔伊茲-亞丁阿拉伯語"],
  ["Arabic - Tunisian", "突尼西亞阿拉伯語"],
  ["Hebrew", "希伯來語"],
  ["Maltese", "馬爾他語"],
  ["Indonesian", "印尼語"],
  ["Malay", "馬來語"],
  ["Tagalog", "他加祿語"],
  ["Cebuano", "宿霧語"],
  ["Javanese", "爪哇語"],
  ["Sundanese", "巽他語"],
  ["Minangkabau", "米南佳保語"],
  ["Balinese", "峇里語"],
  ["Banjar", "班查語"],
  ["Pangasinan", "邦阿西楠語"],
  ["Iloko", "伊洛卡諾語"],
  ["Waray (Philippines)", "瓦瑞語"],
  ["Tamil", "坦米爾語"],
  ["Telugu", "泰盧固語"],
  ["Kannada", "卡納達語"],
  ["Malayalam", "馬拉雅拉姆語"],
  ["Turkish", "土耳其語"],
  ["North Azerbaijani", "北亞塞拜然語"],
  ["Northern Uzbek", "北烏茲別克語"],
  ["Kazakh", "哈薩克語"],
  ["Bashkir", "巴什基爾語"],
  ["Tatar", "韃靼語"],
  ["Thai", "泰語"],
  ["Lao", "寮語"],
  ["Finnish", "芬蘭語"],
  ["Estonian", "愛沙尼亞語"],
  ["Hungarian", "匈牙利語"],
  ["Vietnamese", "越南語"],
  ["Khmer", "高棉語"],
  ["Japanese", "日語"],
  ["Korean", "韓語"],
  ["Georgian", "喬治亞語"],
  ["Basque", "巴斯克語"],
  ["Haitian", "海地克里奧爾語"],
  ["Papiamento", "帕皮阿門托語"],
  ["Kabuverdianu", "維德角克里奧爾語"],
  ["Tok Pisin", "巴布亞皮欽語"],
  ["Swahili", "史瓦希里語"],
];

export function initVlmTab(container, ctx) {
  container.innerHTML = `
    <div class="card">
      <div class="row" style="justify-content:space-between;">
        <h3 style="margin:0;">唯讀視覺語言旁路 (r550_vlm)</h3>
        <button id="vlm-unload" class="btn btn-warn" type="button">暫停並卸載模型 (釋放記憶體)</button>
      </div>
      <div class="row" style="margin-top:8px;">
        <label><input id="vlm-paused" type="checkbox" checked /> 暫停推論 (paused)</label>
        <label>間隔 (s) <input id="vlm-interval" type="number" min="1" max="120" step="0.5" value="5" style="width:76px;" /></label>
        <input id="vlm-lang-search" type="text" placeholder="搜尋 119 種語言..." style="width:170px;" />
        <select id="vlm-lang"></select>
      </div>
      <div style="margin-top:8px;">
        <textarea id="vlm-prompt" rows="2" style="width:100%;">Briefly describe the scene and the main objects in 1-2 sentences.</textarea>
      </div>
      <div class="row" style="margin-top:8px;">
        <button id="vlm-apply" class="btn btn-primary" type="button">套用 VLM 設定</button>
        <span id="vlm-msg" class="mono"></span>
      </div>
    </div>

    <div class="card">
      <h3>最新推論 &amp; 歷史紀錄 (最多 50 筆)</h3>
      <div id="vlm-list"></div>
    </div>
  `;

  const langSearch = container.querySelector("#vlm-lang-search");
  const langSelect = container.querySelector("#vlm-lang");
  const pausedBox = container.querySelector("#vlm-paused");
  const intervalInput = container.querySelector("#vlm-interval");
  const promptInput = container.querySelector("#vlm-prompt");
  const msgEl = container.querySelector("#vlm-msg");
  const listEl = container.querySelector("#vlm-list");
  let selectedLang = "Chinese - Traditional Chinese";

  function renderLanguages(filter = "") {
    const q = filter.trim().toLowerCase();
    langSelect.innerHTML = "";
    for (const [key, label] of VLM_LANGUAGES) {
      if (q && !key.toLowerCase().includes(q) && !label.toLowerCase().includes(q)) continue;
      const opt = document.createElement("option");
      opt.value = key;
      opt.textContent = `${label} (${key})`;
      if (key === selectedLang) opt.selected = true;
      langSelect.appendChild(opt);
    }
  }

  langSearch.addEventListener("input", () => renderLanguages(langSearch.value));
  langSelect.addEventListener("change", () => {
    selectedLang = langSelect.value;
  });

  function escHtml(s) {
    return String(s ?? "")
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function renderHistory(items) {
    if (!items || !items.length) {
      listEl.innerHTML = '<div class="mono">尚無推論紀錄</div>';
      return;
    }
    listEl.innerHTML = items
      .map(
        (it) => `
        <div class="vlm-item">
          ${it.image_b64 ? `<img src="${escHtml(it.image_b64)}" alt="vlm" />` : ""}
          <div>
            <div class="mono">${escHtml(it.model || "?")} · ${escHtml(it.latency_sec)}s · ${escHtml(it.language)} ${it.success ? "" : "[FAIL]"}</div>
            <div>${escHtml(it.response_text || it.error_message || "")}</div>
          </div>
        </div>`
      )
      .join("");
  }

  container.querySelector("#vlm-apply").addEventListener("click", async () => {
    const res = await ctx.api("POST", "/api/vlm/params", {
      paused: pausedBox.checked,
      interval_sec: Number(intervalInput.value || 5),
      language: langSelect.value || selectedLang,
      prompt: promptInput.value,
    });
    msgEl.textContent = res.ok ? "已更新 VLM 參數" : `更新失敗: ${res.message || "VLM 離線"}`;
  });

  container.querySelector("#vlm-unload").addEventListener("click", async () => {
    pausedBox.checked = true;
    const res = await ctx.api("POST", "/api/vlm/unload", {});
    msgEl.textContent = res.ok ? `已卸載: ${res.message}` : `卸載提示: ${res.message}`;
  });

  renderLanguages();
  ctx.api("GET", "/api/vlm/history").then((d) => renderHistory(d.items || []));

  function onTelemetry(frame) {
    if (frame.type === "vlm") renderHistory(frame.items || []);
  }

  return { onTelemetry, getSubscription: () => ({ streams: ["status", "vlm"] }) };
}
