/* Shared console DOM rendering and feedback. */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};

  function $(id) { return document.getElementById(id); }

  /** 写文本：与上次相同则跳过 DOM 写入（蓝图 §5.2.4） */
  function T(el, text) {
    if (!el) return;
    if (el._lastText !== text) {
      el._lastText = text;
      el.textContent = text;
      // 值被省略号截断时给出完整值（hover 才能看到）；没截断就不挂
      // title，免得每个数字都弹出同文案的 tooltip。
      if (el.scrollWidth > el.clientWidth + 1) el.title = text;
      else el.removeAttribute('title');
    }
  }

  function num(v, digits, unit) {
    if (typeof v !== 'number' || !isFinite(v)) return '—';
    var s = v.toFixed(digits);
    if (parseFloat(s) === 0) s = (0).toFixed(digits); // 微小负值别显示成 "-0.0"
    return s + (unit || '');
  }

  function led(el, state) {
    if (!el) return;
    var cls = 'led' + (state === 'on' ? ' on' : state === 'warn' ? ' warn' : state === 'bad' ? ' bad' : '');
    if (el._lastLedCls !== cls) { el._lastLedCls = cls; el.className = cls; }
  }

  function setB(el, text, quality) {
    if (!el) return;
    T(el, text);
    var cls = quality === true ? 'ok-t' : quality === false ? 'bad-t' : quality === 'warn' ? 'warn-t' : '';
    if (el._lastMono === undefined) el._lastMono = el.classList.contains('mono');
    if (el._lastBCls !== cls) {
      el._lastBCls = cls;
      el.className = (el._lastMono ? 'mono ' : '') + cls;
    }
  }

  /**
   * 中间省略：文本超宽时保头保尾（尾段常含频段后缀 _5G 这类关键信息），
   * CSS text-overflow 只会截尾所以这里用 JS 拼 head…tail。按 scrollWidth
   * 估平均字宽得出字符预算，比例字体估算有偏差，超宽时逐字符回退兜底。
   */
  function midEllide(el, text) {
    T(el, text);
    if (el.scrollWidth <= el.clientWidth) return;
    var cw = el.scrollWidth / text.length;
    var n = Math.max(3, Math.floor(el.clientWidth / cw) - 1);
    var head = Math.ceil((n - 1) / 2), tail = n - 1 - head;
    var s2 = text.slice(0, head) + '…' + text.slice(text.length - tail);
    T(el, s2);
    var tries = 3;
    while (el.scrollWidth > el.clientWidth && tries-- > 0 && s2.length > 4) {
      head = Math.max(1, head - 1);
      s2 = text.slice(0, head) + '…' + text.slice(text.length - tail);
      T(el, s2);
    }
  }

  /**
   * 危险按钮的二次确认：第一次点击只把按钮切成「确认态」（文案换成确认
   * 语 + warn 描边），3 秒内再点才执行；超时或失焦自动还原。不弹窗——
   * 极简裁决下危险操作原地确认即可；急停（btn-estop）不走这里，必须一击
   * 生效。返回 true 表示「已执行」，调用方好决定要不要续做。
   */
  function ui_confirm(el, text, onOk) {
    if (!el) return false;
    var armed = el._cfm;
    if (armed) {
      clearTimeout(armed.timer);
      el._cfm = null;
      el.textContent = armed.orig;
      el.classList.remove('cfm');
      el.removeEventListener('blur', armed.reset);
      onOk();
      return true;
    }
    var orig = el.textContent;
    function reset() {
      if (!el._cfm) return;
      clearTimeout(el._cfm.timer);
      el._cfm = null;
      el.textContent = orig;
      el.classList.remove('cfm');
      el.removeEventListener('blur', reset);
    }
    el._cfm = { orig: orig, timer: setTimeout(reset, 3000), reset: reset };
    el.textContent = text;
    el.classList.add('cfm');
    el.addEventListener('blur', reset);
    return false;
  }

  function toast(message, kind) {
    if (!message) return;
    var wrap = $('toasts');
    var el = document.createElement('div');
    el.className = 'toast' + (kind ? ' ' + kind : '');
    el.textContent = message;
    wrap.appendChild(el);
    while (wrap.children.length > 4) wrap.removeChild(wrap.firstChild);
    requestAnimationFrame(function () { el.classList.add('show'); });
    setTimeout(function () {
      el.classList.remove('show');
      setTimeout(function () { if (el.parentNode) el.parentNode.removeChild(el); }, 300);
    }, 3800);
  }

  C.Ui = {
    $: $, T: T, num: num, led: led, setB: setB, midEllide: midEllide,
    ui_confirm: ui_confirm, toast: toast,
  };
})();
