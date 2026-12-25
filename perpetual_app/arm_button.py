"""Deliberate ARM/DISARM gestures; board readiness remains owned by the controller."""
from PySide6.QtCore import Qt,QEvent,QTimer,QElapsedTimer,QVariantAnimation,QEasingCurve,QRectF,Signal
from PySide6.QtGui import QColor,QFont,QLinearGradient,QPainter,QPainterPath,QPen
from PySide6.QtWidgets import QPushButton,QStyle,QStyleOptionButton,QStylePainter,QDialog,QVBoxLayout
from .i18n import t
from .widgets import restyle


class ArmButton(QPushButton):
    confirmed=Signal()
    previewed=Signal()

    def __init__(self,callback=None,*,hold_ms=1500,preview=False):
        super().__init__('ARM'); self.setObjectName('armFlight'); self.setMinimumSize(180,50)
        self.setAutoDefault(False); self.setAutoRepeat(False); self.setCursor(Qt.PointingHandCursor)
        self.setAccessibleName('ARM'); self.setAccessibleDescription(t('Hold the button or the Space key for 1.5 seconds; release to cancel.'))
        self._hold_ms=hold_ms; self._preview=preview; self._disarming=False
        self.setProperty('disarming',False)
        self._source=None; self._key=None; self._press_mode=None; self._holding=False; self._submitted=False; self._progress=0.0
        self._elapsed=QElapsedTimer(); self._last_tick=0
        self._timer=QTimer(self); self._timer.setTimerType(Qt.PreciseTimer); self._timer.setInterval(16); self._timer.timeout.connect(self._advance)
        self._return=QVariantAnimation(self); self._return.setDuration(220); self._return.setEasingCurve(QEasingCurve.OutCubic)
        self._return.valueChanged.connect(self._set_progress)
        self._completion_flash=0.0
        self._completion=QVariantAnimation(self); self._completion.setDuration(360); self._completion.setEasingCurve(QEasingCurve.OutCubic)
        self._completion.setStartValue(1.0); self._completion.setEndValue(0.0)
        self._completion.valueChanged.connect(self._set_completion_flash)
        if callback: self.confirmed.connect(callback)

    def set_disarming(self,value):
        if self._disarming==value: return
        self.cancel_hold(immediate=True); self._disarming=value
        restyle(self,'disarming',value)
        self.setText('DISARM' if value else 'ARM'); self.setAccessibleName(self.text()); self.update()

    def _set_progress(self,value):
        self._progress=float(value); self.update()

    def _set_completion_flash(self,value):
        self._completion_flash=float(value); self.update()

    def cancel_hold(self,*,immediate=False):
        self._timer.stop(); self._holding=False
        self._source=None; self._key=None; self._press_mode=None; self.setDown(False)
        if self._submitted and not immediate: return # An emitted request is awaiting its acknowledged result.
        self._submitted=False; self._return.stop()
        if immediate: self._set_progress(0)
        elif self._progress:
            self._return.setStartValue(self._progress); self._return.setEndValue(0.0); self._return.start()

    def _begin_hold(self,source,key=None):
        if self._submitted or self._source is not None: return
        self._completion.stop(); self._set_completion_flash(0)
        self._return.stop(); self._source=source; self._key=key; self._press_mode='disarm' if self._disarming else 'arm'; self._holding=True
        self.setDown(True); self._set_progress(0); self._last_tick=0; self._elapsed.start(); self._timer.start()

    def _advance(self):
        if not self._holding or not self.isEnabled() or not self.isVisible() or self.visibleRegion().isEmpty():
            self.cancel_hold(immediate=True); return
        elapsed=self._elapsed.elapsed()
        if elapsed-self._last_tick>250: # A stalled UI must not complete a gesture after queued input has gone stale.
            self.cancel_hold(); return
        self._last_tick=elapsed; self._set_progress(min(1.0,elapsed/self._hold_ms))
        if elapsed>=self._hold_ms:
            self._timer.stop(); self._holding=False; self._submitted=True; self.setDown(False)
            self._completion.stop(); self._set_completion_flash(1); self._completion.start()
            if self._preview: # previewed lets the tests count completed holds.
                self.set_disarming(not self._disarming); self.previewed.emit()
            else: self.confirmed.emit()

    def set_request_pending(self,pending):
        if not pending and self._submitted and not self._preview:
            self._submitted=False; self.cancel_hold(immediate=not self.isEnabled())

    def mousePressEvent(self,event):
        if event.button()!=Qt.LeftButton or not self.isEnabled(): event.ignore(); return
        self.setFocus(Qt.MouseFocusReason)
        self._begin_hold('mouse'); event.accept()

    def mouseReleaseEvent(self,event):
        self.cancel_hold(); event.accept() # Never reuse a completed gesture's release in the new state.

    def mouseMoveEvent(self,event):
        if self._holding and self._source=='mouse' and not self.rect().contains(event.position().toPoint()): self.cancel_hold()
        super().mouseMoveEvent(event)

    def mouseDoubleClickEvent(self,event): event.accept()

    def leaveEvent(self,event):
        if self._holding and self._source=='mouse': self.cancel_hold()
        super().leaveEvent(event)

    def keyPressEvent(self,event):
        if event.key() in (Qt.Key_Space,Qt.Key_Return,Qt.Key_Enter):
            if not event.isAutoRepeat() and self.isEnabled() and self._source is None:
                self._begin_hold('keyboard',event.key())
            event.accept(); return
        if event.key()==Qt.Key_Escape and self._holding: self.cancel_hold(); event.accept(); return
        super().keyPressEvent(event)

    def keyReleaseEvent(self,event):
        if event.key() in (Qt.Key_Space,Qt.Key_Return,Qt.Key_Enter):
            if not event.isAutoRepeat() and self._source=='keyboard' and event.key()==self._key:
                self.cancel_hold()
            event.accept(); return
        super().keyReleaseEvent(event)

    def focusOutEvent(self,event):
        self.cancel_hold(); super().focusOutEvent(event)

    def hideEvent(self,event):
        self._completion.stop(); self._set_completion_flash(0)
        self.cancel_hold(immediate=True); super().hideEvent(event)

    def changeEvent(self,event):
        if event.type()==QEvent.EnabledChange:
            if not self.isEnabled(): self.cancel_hold(immediate=not self._submitted)
            elif self._submitted: self._submitted=False; self.cancel_hold()
        super().changeEvent(event)

    def paintEvent(self,event):
        option=QStyleOptionButton(); self.initStyleOption(option); option.text=''
        painter=QStylePainter(self); painter.setRenderHint(QPainter.Antialiasing); painter.drawControl(QStyle.CE_PushButton,option)
        box=QRectF(self.rect()).adjusted(1,1,-1,-1)
        if self._progress:
            painter.save(); clip=QPainterPath(); clip.addRoundedRect(box,7,7); painter.setClipPath(clip)
            edge=box.left()+box.width()*self._progress
            fill=QLinearGradient(box.left(),0,edge,0)
            fill.setColorAt(0,QColor('#982b30' if self._disarming else '#12653f')); fill.setColorAt(1,QColor('#ef7568' if self._disarming else '#55c68c'))
            painter.fillRect(QRectF(box.left(),box.top(),edge-box.left(),box.height()),fill)
            shine=QLinearGradient(edge-30,0,edge+8,0)
            shine.setColorAt(0,QColor(255,255,255,0)); shine.setColorAt(.75,QColor(255,255,255,65)); shine.setColorAt(1,QColor(255,255,255,0))
            painter.fillRect(QRectF(edge-30,box.top(),38,box.height()),shine)
            painter.fillRect(QRectF(box.left(),box.bottom()-3,edge-box.left(),3),QColor(255,255,255,180)); painter.restore()
        if self._completion_flash:
            # Gesture feedback only: actual arming/disarming still waits for the board.
            flash=self._completion_flash; inset=5*flash
            painter.save(); painter.setPen(Qt.NoPen); painter.setBrush(QColor(255,255,255,int(65*flash))); painter.drawRoundedRect(box,7,7)
            painter.setBrush(Qt.NoBrush); painter.setPen(QPen(QColor(255,255,255,int(220*flash)),2))
            painter.drawRoundedRect(box.adjusted(inset,inset,-inset,-inset),6,6); painter.restore()
        title=self.text(); subtitle=''
        if self._holding:
            title=t('KEEP HOLDING'); subtitle=f'{self._progress*self._hold_ms/1000:.1f} / {self._hold_ms/1000:.1f} s'
        elif self._submitted:
            title=t('SENDING REQUEST…'); subtitle=t('Waiting for the board')
        elif self.isEnabled(): subtitle=t('Hold · 1.5 s')
        painter.setPen(self.palette().buttonText().color()); font=QFont(self.font())
        if subtitle:
            if self._holding or self._submitted: font.setPixelSize(12)
            painter.setFont(font); painter.drawText(QRectF(4,4,self.width()-8,24),Qt.AlignCenter,title)
            font.setPixelSize(10); font.setWeight(QFont.Normal); font.setLetterSpacing(QFont.AbsoluteSpacing,.2)
            painter.setFont(font); painter.drawText(QRectF(4,29,self.width()-8,15),Qt.AlignCenter,subtitle)
        else:
            painter.setFont(font); painter.drawText(self.rect(),Qt.AlignCenter,title)


class ArmButtonPreview(QDialog):
    """Isolated, temporary animation test. Creates no controller or device connection."""
    def __init__(self):
        from .widgets import ASSETS,button,card,label,row
        super().__init__(); self.setWindowTitle(t('Perpetual · ARM / DISARM preview')); self.setObjectName('canvas')
        self.setStyleSheet((ASSETS/'style.qss').read_text(encoding='utf-8')); self.resize(520,300)
        box=QVBoxLayout(self); box.setContentsMargins(20,20,20,20)
        frame,body=card(t('ARM / DISARM button preview')); box.addWidget(frame)
        hint=label(t('Green ARM: hold for 1.5 seconds. It becomes red DISARM: hold another 1.5 seconds to disarm. This preview does not command the board.'),'hint')
        hint.setWordWrap(True); body.addWidget(hint)
        self.arm_button=ArmButton(preview=True); body.addLayout(row(None,self.arm_button,None))
        hint=label(t('Release before the end to cancel. You can also use the Space key.'),'hint'); hint.setWordWrap(True); body.addWidget(hint)
        box.addLayout(row(None,button(t('Close preview'),self.close)))

    def close_from_terminal(self): self.close()
