(() => {
  const reducedMotion = window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  const BASE = "./research-assets/stg-cotrack/frames";

  const compScenarios = {
    a: {
      prefix: "comp_a",
      notes: [
        "t₁：地面前视清晰观测到红色货车，两种协同方法均能稳定检出目标。",
        "t₂：前景白色厢式货车开始横穿视野，地面视角可见区域迅速缩小，对比基线定位开始受阻。",
        "t₃：红色货车在地面视角下已被完全遮挡，对比基线发生漏检，STG-CoTrack 依托 STG-SCM 语义链与辅助视角观测保持稳定锁定。",
        "t₄：持续完全遮挡阶段，对比基线仍连续漏检，STG-CoTrack 借助 STG-Aggregation 保留高置信辅助端实例维持紧密三维框贴合。",
        "t₅：遮挡后期目标仍处于地面盲区，STG-CoTrack 全程 5 个关键时刻零漏检且三维定位一致。"
      ],
      badges: [
        { base: "检出", baseWarn: false, ours: "稳定跟踪" },
        { base: "检出", baseWarn: false, ours: "稳定跟踪" },
        { base: "漏检", baseWarn: true, ours: "盲区续跟" },
        { base: "漏检", baseWarn: true, ours: "盲区续跟" },
        { base: "漏检", baseWarn: true, ours: "盲区续跟" }
      ]
    },
    b: {
      prefix: "comp_b",
      notes: [
        "t₁：目标黑色轿车驶入路侧立杆前，地面与空中双端均可观测，两种方法均能检出。",
        "t₂：立杆遮挡车身主体，单端外观受阻且跨端关联失效，对比基线开始漏检，STG-CoTrack 保持准确三维定位。",
        "t₃：车辆正通过杆体中心遮挡区，对比基线持续漏检，STG-CoTrack 通过 STG-GAT 位姿校正语义与几何边偏置维持高可靠关联。",
        "t₄：车辆驶离杆体边缘过程中对比基线仍未恢复，STG-CoTrack 平滑衔接轨迹。",
        "t₅：目标在地面视野重现，STG-CoTrack 在“显露—遮挡—重现”全过程保持连续无断轨跟踪。"
      ],
      badges: [
        { base: "检出", baseWarn: false, ours: "稳定跟踪" },
        { base: "漏检", baseWarn: true, ours: "稳定跟踪" },
        { base: "漏检", baseWarn: true, ours: "稳定跟踪" },
        { base: "漏检", baseWarn: true, ours: "稳定跟踪" },
        { base: "重现", baseWarn: false, ours: "连续无断轨" }
      ]
    }
  };

  const ablScenarios = {
    a: {
      prefix: "abl_a",
      notes: [
        "t₁（持续地面盲区）：目标货车全程被前方摩托车完全遮挡、仅辅助视角可见；完整模型贴合准确，M3（距离匹配）首帧即漏检。",
        "t₂：移除 STG-Aggregation 的 M1 发生明显位置漂移，移除 STG-SCM 的 M2 出现显著航向角扭转；完整模型位置与航向均稳定。",
        "t₃：M1 在主端缺失区域漏检，M3 产生跨端偏移；完整模型借助三模块协同保持紧贴真值框。",
        "t₄：M3 再次漏检，M1 框体偏移明显；完整模型稳定保持三维框一致性。",
        "t₅：M1 与 M3 均漏检，M2 再次发生姿态扭转；完整模型全部 5 帧稳定锁定目标。"
      ],
      badges: [
        { full: "精准贴合", m1: "检出", m1w: false, m2: "检出", m2w: false, m3: "漏检", m3w: true },
        { full: "精准贴合", m1: "位置漂移", m1w: true, m2: "航向扭转", m2w: true, m3: "检出", m3w: false },
        { full: "精准贴合", m1: "漏检", m1w: true, m2: "检出", m2w: false, m3: "位置偏移", m3w: true },
        { full: "精准贴合", m1: "轻微偏移", m1w: true, m2: "检出", m2w: false, m3: "漏检", m3w: true },
        { full: "精准贴合", m1: "漏检", m1w: true, m2: "航向扭转", m2w: true, m3: "漏检", m3w: true }
      ]
    },
    b: {
      prefix: "abl_b",
      notes: [
        "t₁（重度遮挡初期）：目标轿车被前方蓝色车辆重度遮挡；M1、M2、M3 全部漏检，完整模型依托辅助端未匹配实例保留成功检出。",
        "t₂：目标仍处重度遮挡阶段；三组消融模型继续连续漏检，完整模型保持连续稳定跟踪。",
        "t₃（开始显露）：目标逐步驶出遮挡，M1 仍未恢复检出，M2 产生明显位置偏移；完整模型平滑衔接双端观测。",
        "t₄：目标车身大部分显露，各模型陆续恢复检测，完整模型三维定位与航向角保持最佳贴合。",
        "t₅：目标完全显露，完整模型在整个“重度遮挡→显露”过渡过程中实现零断轨连续跟踪。"
      ],
      badges: [
        { full: "盲区检出", m1: "漏检", m1w: true, m2: "漏检", m2w: true, m3: "漏检", m3w: true },
        { full: "连续跟踪", m1: "漏检", m1w: true, m2: "漏检", m2w: true, m3: "漏检", m3w: true },
        { full: "平滑衔接", m1: "漏检", m1w: true, m2: "位置偏移", m2w: true, m3: "恢复检出", m3w: false },
        { full: "精准贴合", m1: "恢复检出", m1w: false, m2: "恢复检出", m2w: false, m3: "检出", m3w: false },
        { full: "精准贴合", m1: "检出", m1w: false, m2: "检出", m2w: false, m3: "检出", m3w: false }
      ]
    }
  };

  function setupPlayer({
    rootId,
    scenarios,
    rows,
    renderExtras,
    intervalMs = 1350
  }) {
    const root = document.getElementById(rootId);
    if (!root) return;

    let sceneKey = "a";
    let step = 0;
    let timer = null;

    const tabs = Array.from(root.querySelectorAll(".tab-btn"));
    const pills = Array.from(root.querySelectorAll(".step-pill"));
    const playBtn = root.querySelector(".play-btn");
    const noteEl = root.querySelector(".viewer-note");

    function update() {
      const sc = scenarios[sceneKey];
      rows.forEach((r) => {
        const img = root.querySelector(`img[data-row="${r}"]`);
        if (img) {
          img.src = `${BASE}/${sc.prefix}_${r}_${step}.webp`;
        }
      });
      tabs.forEach((btn) => {
        btn.setAttribute("aria-selected", String(btn.dataset.scene === sceneKey));
      });
      pills.forEach((btn) => {
        btn.setAttribute("aria-pressed", String(Number(btn.dataset.step) === step));
      });
      if (noteEl) {
        noteEl.innerHTML = `<strong>时刻诊断：</strong>${sc.notes[step]}`;
      }
      if (renderExtras) {
        renderExtras(root, sc, step);
      }
    }

    function stop() {
      if (timer) {
        clearInterval(timer);
        timer = null;
      }
      if (playBtn) {
        playBtn.textContent = "▶ 自动播放";
        playBtn.setAttribute("aria-pressed", "false");
      }
    }

    function start() {
      stop();
      timer = setInterval(() => {
        step = (step + 1) % 5;
        update();
      }, intervalMs);
      if (playBtn) {
        playBtn.textContent = "⏸ 暂停播放";
        playBtn.setAttribute("aria-pressed", "true");
      }
    }

    tabs.forEach((btn) => {
      btn.addEventListener("click", () => {
        sceneKey = btn.dataset.scene;
        step = 0;
        update();
      });
    });

    pills.forEach((btn) => {
      btn.addEventListener("click", () => {
        stop();
        step = Number(btn.dataset.step);
        update();
      });
    });

    if (playBtn) {
      playBtn.addEventListener("click", () => {
        if (timer) stop();
        else start();
      });
    }

    update();
    if (!reducedMotion) {
      start();
    }
  }

  setupPlayer({
    rootId: "comp-viewer",
    scenarios: compScenarios,
    rows: ["ground", "aerial", "baseline", "ours"],
    renderExtras: (root, sc, step) => {
      const b = sc.badges[step];
      const baseBadge = root.querySelector('[data-badge="baseline"]');
      const oursBadge = root.querySelector('[data-badge="ours"]');
      if (baseBadge) {
        baseBadge.textContent = b.base;
        baseBadge.classList.toggle("is-warn", b.baseWarn);
      }
      if (oursBadge) {
        oursBadge.textContent = b.ours;
      }
    }
  });

  setupPlayer({
    rootId: "abl-viewer",
    scenarios: ablScenarios,
    rows: ["ground", "full", "m1", "m2", "m3"],
    intervalMs: 1500,
    renderExtras: (root, sc, step) => {
      const b = sc.badges[step];
      const map = [
        ["full", b.full, false],
        ["m1", b.m1, b.m1w],
        ["m2", b.m2, b.m2w],
        ["m3", b.m3, b.m3w]
      ];
      map.forEach(([key, text, warn]) => {
        const el = root.querySelector(`[data-badge="${key}"]`);
        if (el) {
          el.textContent = text;
          el.classList.toggle("is-warn", warn);
        }
      });
    }
  });

  // BibTeX one-click copy
  const copyBtn = document.getElementById("copy-bibtex-btn");
  const bibEl = document.getElementById("bibtex-content");
  if (copyBtn && bibEl) {
    copyBtn.addEventListener("click", async () => {
      try {
        await navigator.clipboard.writeText(bibEl.textContent.trim());
        copyBtn.textContent = "已复制 BibTeX";
        setTimeout(() => {
          copyBtn.textContent = "复制 BibTeX";
        }, 1800);
      } catch {
        copyBtn.textContent = "请手动选择复制";
      }
    });
  }
})();
