/* =====================================================================
 * app-camera.js — 相机预览、旋转缓存与截图。
 * Camera preview, cached rotation, and canvas snapshots.
 * ===================================================================== */
(function () {
  'use strict';
  var C = window.C50C = window.C50C || {};
  var A = C.App = C.App || {};
  var Store = C.Store;
  var ui = Store.state.ui;

  var ROTATION_KEY = 'iir_cam_rot';
  var camRotationDeg = 0;
  try { camRotationDeg = Number(localStorage.getItem(ROTATION_KEY)) || 0; } catch (e) { /* ignore */ }
  var camImg;
  var camDirty = false;

  function bindCamera() {
    camImg = new Image();
    camImg.onload = function () { camDirty = true; };
    document.getElementById('btn-snap').addEventListener('click', captureSnapshot);
  }

  function setCameraRotation(value) {
    var deg = Number(value);
    if (deg !== 0 && deg !== 90 && deg !== 180 && deg !== 270) deg = 0;
    camRotationDeg = deg;
    camDirty = true;
    try { localStorage.setItem(ROTATION_KEY, String(deg)); } catch (e) { /* ignore */ }
  }

  function captureSnapshot() {
    if (!camImg.src || !camImg.complete || !camImg.naturalWidth) { A.util.toast('暂无相机帧', 'bad'); return; }
    document.getElementById('cam').toBlob(function (blob) {
      if (!blob) { A.util.toast('截图失败', 'bad'); return; }
      var a = document.createElement('a');
      a.href = URL.createObjectURL(blob);
      a.download = 'c50c-' + Date.now() + '.png';
      a.click();
      setTimeout(function () { URL.revokeObjectURL(a.href); }, 1000);
    }, 'image/png');
  }

  function onImgFrame() {
    var img = Store.state.img;
    if (!img || !img.d) return;
    camImg.src = 'data:' + (img.mime || 'image/png') + ';base64,' + img.d;
  }

  function camFrame() {
    if (!camDirty || ui.page !== 'control') return;
    camDirty = false;
    var cv = document.getElementById('cam');
    var cx = cv.getContext('2d');
    var deg = ((camRotationDeg % 360) + 360) % 360;
    var swap = (deg === 90 || deg === 270);
    var tw = swap ? 480 : 640;
    var th = swap ? 640 : 480;
    if (cv.width !== tw || cv.height !== th) {
      cv.width = tw;
      cv.height = th;
    }
    if (deg === 0) {
      cx.drawImage(camImg, 0, 0, tw, th);
    } else {
      cx.save();
      cx.clearRect(0, 0, tw, th);
      cx.translate(tw / 2, th / 2);
      cx.rotate(deg * Math.PI / 180);
      var dw = swap ? th : tw;
      var dh = swap ? tw : th;
      cx.drawImage(camImg, -dw / 2, -dh / 2, dw, dh);
      cx.restore();
    }
    // 辅助线（九宫格 + 十字细线）叠在视频上，默认关；只在开启时画
    if (ui.guide) {
      cx.strokeStyle = 'rgba(231,233,239,0.5)';
      cx.lineWidth = 1;
      for (var i = 1; i < 3; i++) {
        var x = cv.width * i / 3, y = cv.height * i / 3;
        cx.beginPath(); cx.moveTo(x, 0); cx.lineTo(x, cv.height); cx.stroke();
        cx.beginPath(); cx.moveTo(0, y); cx.lineTo(cv.width, y); cx.stroke();
      }
      // 中心十字：比网格线淡一档，不抢视觉
      cx.strokeStyle = 'rgba(231,233,239,0.35)';
      cx.beginPath(); cx.moveTo(cv.width / 2, 0); cx.lineTo(cv.width / 2, cv.height); cx.stroke();
      cx.beginPath(); cx.moveTo(0, cv.height / 2); cx.lineTo(cv.width, cv.height / 2); cx.stroke();
    }
  }

  A.Camera = { bind: bindCamera, frame: camFrame, receive: onImgFrame, setRotation: setCameraRotation };
})();
