const KINDS = {
  image: ["jpg", "jpeg", "png", "gif", "webp", "avif", "svg", "bmp", "heic"],
  video: ["mp4", "m4v", "mov", "webm"],
  audio: ["mp3", "m4a", "wav", "ogg", "flac", "aac"],
  text: ["md", "txt", "json", "jsonl", "yaml", "yml", "toml", "csv", "tsv", "log", "py", "js", "mjs", "ts", "tsx", "jsx", "sh", "zsh", "rs", "go", "css", "xml", "ini", "conf", "sql", "diff", "patch"],
};
const LABEL_COLORS = { pdf: "#ff3b30", html: "#ff9500", htm: "#ff9500", zip: "#8e8e93", key: "#007aff", pages: "#ff9500", numbers: "#34c759", xlsx: "#34c759", docx: "#007aff", pptx: "#ff9500" };
const ROOT_NAME = "Files";
const SVG_NS = "http://www.w3.org/2000/svg";

const data = readData();
const state = {
  sort: localStorage.getItem("sort") || "name",
  view: localStorage.getItem("view") || "list",
  results: null,
};

const $ = (selector) => document.querySelector(selector);

if (data.kind !== "Index") {
  location.replace(location.pathname);
} else {
  init();
}

function readData() {
  const encoded = document.getElementById("index-data").innerHTML.trim();
  const bytes = Uint8Array.from(atob(encoded), (c) => c.charCodeAt(0));
  return JSON.parse(new TextDecoder().decode(bytes));
}

function init() {
  const segments = data.href.split("/").filter(Boolean);
  const title = segments.length ? decodeURIComponent(segments.at(-1)) : ROOT_NAME;
  document.title = title;
  $("h1").textContent = title;
  $(".bar-title").textContent = title;

  if (segments.length) {
    const back = $(".back");
    back.hidden = false;
    back.href = "/" + segments.slice(0, -1).map((s) => s + "/").join("");
    back.querySelector("span").textContent = segments.length > 1 ? decodeURIComponent(segments.at(-2)) : ROOT_NAME;
  }

  for (const button of document.querySelectorAll("[data-sort]")) {
    button.addEventListener("click", () => setSort(button.dataset.sort));
  }
  for (const button of document.querySelectorAll("[data-view]")) {
    button.addEventListener("click", () => setView(button.dataset.view));
  }
  setupSearch();
  setupScroll();
  setupLook();
  setView(state.view);
  setSort(state.sort);
  openFromHash();
}

function setSort(sort) {
  state.sort = sort;
  localStorage.setItem("sort", sort);
  for (const button of document.querySelectorAll("[data-sort]")) {
    button.setAttribute("aria-pressed", String(button.dataset.sort === sort));
  }
  render();
}

function setView(view) {
  state.view = view;
  localStorage.setItem("view", view);
  document.body.dataset.view = view;
  for (const button of document.querySelectorAll("[data-view]")) {
    button.setAttribute("aria-pressed", String(button.dataset.view === view));
  }
}

function entries() {
  const list = (state.results ?? data.paths).map(toEntry);
  const byName = (a, b) => a.label.localeCompare(b.label, undefined, { numeric: true, sensitivity: "base" });
  if (state.sort === "date") return list.sort((a, b) => b.mtime - a.mtime || byName(a, b));
  return list.sort((a, b) => Number(b.isDir) - Number(a.isDir) || byName(a, b));
}

function toEntry(item) {
  const isDir = item.path_type.endsWith("Dir");
  const parts = item.name.split("/");
  const label = parts.at(-1);
  const ext = isDir || !label.includes(".") ? "" : label.split(".").pop().toLowerCase();
  const base = data.href === "/" ? "" : data.href;
  const url = base + "/" + parts.map(encodeURIComponent).join("/") + (isDir ? "/" : "");
  const kind = isDir ? "dir" : Object.keys(KINDS).find((k) => KINDS[k].includes(ext)) ?? "file";
  return { ...item, isDir, label, ext, url, kind, where: parts.slice(0, -1).join("/") };
}

function render() {
  const list = entries();
  const items = $(".items");
  items.replaceChildren(...list.map(renderItem));
  state.previewable = list.filter((e) => ["image", "video", "audio", "text"].includes(e.kind));
  const count = list.length;
  $(".count").textContent = state.results ? `${count} ${count === 1 ? "result" : "results"}` : `${count} ${count === 1 ? "item" : "items"}`;
  const empty = $(".empty");
  empty.hidden = count > 0;
  empty.textContent = state.results ? "No results" : "Empty folder";
  observeVideos();
}

function renderItem(entry) {
  const li = el("li", "item");
  const a = el("a");
  a.href = entry.url;
  a.append(renderThumb(entry));
  const text = el("span", "text");
  const name = el("span", "name");
  name.textContent = entry.label;
  const sub = el("span", "sub");
  sub.textContent = subtitle(entry);
  text.append(name, sub);
  a.append(text);
  if (entry.isDir) a.append(icon("0 0 8 14", "M1.5 1.5 6.5 7l-5 5.5", "chev"));
  if (["image", "video", "audio", "text"].includes(entry.kind)) {
    a.addEventListener("click", (event) => {
      if (event.metaKey || event.ctrlKey || event.shiftKey) return;
      event.preventDefault();
      openLook(entry, true);
    });
  }
  li.append(a);
  return li;
}

function renderThumb(entry) {
  const box = el("span", "thumb");
  if (entry.isDir) {
    const svg = document.createElementNS(SVG_NS, "svg");
    svg.setAttribute("viewBox", "0 0 40 34");
    svg.setAttribute("class", "folder");
    svg.setAttribute("aria-hidden", "true");
    svg.innerHTML = '<path class="tab" d="M2 5a3 3 0 0 1 3-3h9.6a3 3 0 0 1 2.2 1l2.4 2.6H35a3 3 0 0 1 3 3V10H2z"/><path d="M2 9.5a2.5 2.5 0 0 1 2.5-2.5h31A2.5 2.5 0 0 1 38 9.5V29a3 3 0 0 1-3 3H5a3 3 0 0 1-3-3z"/>';
    box.append(svg);
  } else if (entry.kind === "image") {
    const img = el("img");
    img.loading = "lazy";
    img.decoding = "async";
    img.alt = "";
    img.src = entry.url;
    box.append(img);
  } else if (entry.kind === "video") {
    const video = el("video");
    video.muted = true;
    video.playsInline = true;
    video.preload = "none";
    video.dataset.src = entry.url + "#t=0.1";
    box.append(video, icon("0 0 16 16", "M4 2.5v11l9.5-5.5z", "play"));
  } else {
    const doc = el("span", "doc");
    const label = el("span");
    label.textContent = entry.ext.slice(0, 4);
    if (LABEL_COLORS[entry.ext]) doc.style.setProperty("--kind", LABEL_COLORS[entry.ext]);
    doc.append(label);
    box.append(doc);
  }
  return box;
}

const videoObserver = new IntersectionObserver((records) => {
  for (const record of records) {
    if (!record.isIntersecting) continue;
    const video = record.target;
    video.preload = "metadata";
    video.src = video.dataset.src;
    videoObserver.unobserve(video);
  }
}, { rootMargin: "200px" });

function observeVideos() {
  for (const video of document.querySelectorAll(".thumb video[data-src]")) videoObserver.observe(video);
}

function subtitle(entry) {
  const date = formatDate(entry.mtime);
  const detail = entry.isDir ? `${entry.size} ${entry.size === 1 ? "item" : "items"}` : formatSize(entry.size);
  const parts = state.results && entry.where ? [entry.where, date] : [date, detail];
  return parts.join(" · ");
}

function formatDate(ms) {
  const date = new Date(ms);
  const now = new Date();
  if (date.toDateString() === now.toDateString()) {
    return date.toLocaleTimeString(undefined, { hour: "numeric", minute: "2-digit" });
  }
  const options = { month: "short", day: "numeric" };
  if (date.getFullYear() !== now.getFullYear()) options.year = "numeric";
  return date.toLocaleDateString(undefined, options);
}

function formatSize(bytes) {
  if (bytes < 1000) return `${bytes} bytes`;
  const units = ["KB", "MB", "GB", "TB"];
  let value = bytes / 1000;
  let unit = 0;
  while (value >= 1000 && unit < units.length - 1) {
    value /= 1000;
    unit += 1;
  }
  return `${value < 10 ? value.toFixed(1) : Math.round(value)} ${units[unit]}`;
}

function setupSearch() {
  const form = $(".search");
  const input = form.querySelector("input");
  if (!data.allow_search) {
    form.hidden = true;
    return;
  }
  let timer;
  let controller;
  form.addEventListener("submit", (event) => {
    event.preventDefault();
    input.blur();
  });
  input.addEventListener("input", () => {
    clearTimeout(timer);
    timer = setTimeout(async () => {
      const query = input.value.trim();
      controller?.abort();
      if (!query) {
        state.results = null;
        render();
        return;
      }
      controller = new AbortController();
      try {
        const response = await fetch(`?q=${encodeURIComponent(query)}&json`, { signal: controller.signal });
        state.results = (await response.json()).paths;
        render();
      } catch (error) {
        if (error.name !== "AbortError") throw error;
      }
    }, 150);
  });
  document.addEventListener("keydown", (event) => {
    if (event.key === "/" && document.activeElement !== input && $(".look").hidden) {
      event.preventDefault();
      input.focus();
    }
  });
}

function setupScroll() {
  const heading = $("h1");
  const observer = new IntersectionObserver(([record]) => {
    document.body.classList.toggle("scrolled", !record.isIntersecting);
  }, { rootMargin: "-44px 0px 0px 0px" });
  observer.observe(heading);
}

const look = { index: -1, startX: 0, dx: 0, dragging: false };

function setupLook() {
  const stage = $(".look-stage");
  $(".look-close").addEventListener("click", () => history.back());
  window.addEventListener("popstate", () => {
    const entry = entryFromHash();
    if (entry) openLook(entry, false);
    else closeLook();
  });
  document.addEventListener("keydown", (event) => {
    if ($(".look").hidden) return;
    if (event.key === "Escape") history.back();
    if (event.key === "ArrowRight") step(1);
    if (event.key === "ArrowLeft") step(-1);
  });
  stage.addEventListener("pointerdown", (event) => {
    if (event.pointerType === "mouse" || (window.visualViewport?.scale ?? 1) > 1.01) return;
    look.dragging = true;
    look.startX = event.clientX;
    look.dx = 0;
    look.t = performance.now();
    stage.setPointerCapture(event.pointerId);
  });
  stage.addEventListener("pointermove", (event) => {
    if (!look.dragging) return;
    look.dx = event.clientX - look.startX;
    const slide = stage.firstElementChild;
    if (slide) {
      slide.style.transition = "none";
      slide.style.transform = `translateX(${look.dx}px)`;
    }
  });
  const end = () => {
    if (!look.dragging) return;
    look.dragging = false;
    const velocity = look.dx / Math.max(1, performance.now() - look.t);
    const width = stage.clientWidth;
    const direction = look.dx < 0 ? 1 : -1;
    const next = look.index + direction;
    const commit = (Math.abs(look.dx) > width * 0.25 || Math.abs(velocity) > 0.5) && next >= 0 && next < state.previewable.length;
    const slide = stage.firstElementChild;
    if (!slide) return;
    slide.style.transition = "transform 280ms cubic-bezier(0.2, 0.8, 0.2, 1)";
    if (commit) {
      slide.style.transform = `translateX(${-direction * width}px)`;
      slide.addEventListener("transitionend", () => step(direction, direction * width), { once: true });
    } else {
      slide.style.transform = "";
    }
  };
  stage.addEventListener("pointerup", end);
  stage.addEventListener("pointercancel", end);
}

function entryFromHash() {
  if (!location.hash) return null;
  const name = decodeURIComponent(location.hash.slice(1));
  return state.previewable.find((e) => e.name === name) ?? null;
}

function openFromHash() {
  const entry = entryFromHash();
  if (entry) {
    history.replaceState(null, "", location.pathname);
    openLook(entry, true);
  }
}

function openLook(entry, push) {
  const index = state.previewable.indexOf(entry);
  if (index < 0) return;
  if (push) history.pushState({ look: true }, "", "#" + encodeURIComponent(entry.name));
  const panel = $(".look");
  if (panel.hidden) {
    panel.hidden = false;
    document.body.style.overflow = "hidden";
    requestAnimationFrame(() => panel.classList.add("open"));
  }
  show(index, 0);
}

function closeLook() {
  const panel = $(".look");
  if (panel.hidden) return;
  panel.classList.remove("open");
  document.body.style.overflow = "";
  const stage = $(".look-stage");
  stage.querySelectorAll("video, audio").forEach((media) => media.pause());
  const finish = () => {
    panel.hidden = true;
    stage.replaceChildren();
  };
  if (matchMedia("(prefers-reduced-motion: reduce)").matches) finish();
  else panel.addEventListener("transitionend", finish, { once: true });
}

function step(direction, fromX) {
  const next = look.index + direction;
  if (next < 0 || next >= state.previewable.length) return;
  history.replaceState({ look: true }, "", "#" + encodeURIComponent(state.previewable[next].name));
  show(next, fromX ?? 0);
}

function show(index, fromX) {
  look.index = index;
  const entry = state.previewable[index];
  $(".look-title").textContent = entry.label;
  $(".look-open").href = entry.url;
  const stage = $(".look-stage");
  stage.querySelectorAll("video, audio").forEach((media) => media.pause());
  const slide = el("div", "slide");
  if (entry.kind === "image") {
    const img = el("img");
    img.src = entry.url;
    img.alt = entry.label;
    slide.append(img);
  } else if (entry.kind === "video" || entry.kind === "audio") {
    const media = el(entry.kind);
    media.src = entry.url;
    media.controls = true;
    media.playsInline = true;
    slide.append(media);
  } else {
    const pre = el("pre");
    slide.append(pre);
    fetch(entry.url).then((r) => r.text()).then((text) => { pre.textContent = text; });
  }
  if (fromX) {
    slide.style.transform = `translateX(${fromX}px)`;
    requestAnimationFrame(() => {
      slide.style.transition = "transform 280ms cubic-bezier(0.2, 0.8, 0.2, 1)";
      slide.style.transform = "";
    });
  }
  stage.replaceChildren(slide);
}

function el(tag, className) {
  const node = document.createElement(tag);
  if (className) node.className = className;
  return node;
}

function icon(viewBox, d, className) {
  const svg = document.createElementNS(SVG_NS, "svg");
  svg.setAttribute("viewBox", viewBox);
  svg.setAttribute("class", className);
  svg.setAttribute("aria-hidden", "true");
  const path = document.createElementNS(SVG_NS, "path");
  path.setAttribute("d", d);
  svg.append(path);
  return svg;
}
