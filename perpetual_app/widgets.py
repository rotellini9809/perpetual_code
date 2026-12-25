"""Reusable Qt widgets and layout helpers."""
from pathlib import Path
from PySide6.QtCore import QDir
from PySide6.QtWidgets import QWidget, QLabel, QFrame, QVBoxLayout, QHBoxLayout, QPushButton, QTableWidget, QTableWidgetItem, QHeaderView



ASSETS=Path(__file__).with_name('assets')
QDir.addSearchPath('perpetual',str(ASSETS))


def restyle(widget,name,value):
    """Set a style property (or the objectName) and re-apply the stylesheet when it changes."""
    if (widget.objectName() if name=='objectName' else widget.property(name))==value: return
    if name=='objectName': widget.setObjectName(value)
    else: widget.setProperty(name,value)
    widget.style().unpolish(widget); widget.style().polish(widget)


def fill_table(widget,rows):
    if widget.rowCount()!=len(rows): widget.setRowCount(len(rows))
    for i,values in enumerate(rows):
        for j,value in enumerate(values):
            text=str(value); item=widget.item(i,j)
            if item is None: widget.setItem(i,j,QTableWidgetItem(text))
            elif item.text()!=text: item.setText(text); item.setToolTip('')


def label(text='', name=None):
    widget=QLabel(text)
    if name: widget.setObjectName(name)
    return widget


def button(text, callback=None, kind=None):
    widget=QPushButton(text)
    if kind: widget.setObjectName(kind)
    if callback: widget.clicked.connect(lambda:callback())
    return widget


def create_page(title,subtitle,widget=None):
    widget=widget if widget is not None else QWidget(); widget.setObjectName('canvas')
    layout=QVBoxLayout(widget); layout.setContentsMargins(0,0,0,0); layout.setSpacing(18)
    layout.addWidget(label(title,'title'))
    if subtitle: sub=label(subtitle,'subtitle'); sub.setWordWrap(True); layout.addWidget(sub)
    return widget,layout


def card(title=None):
    frame=QFrame(); frame.setObjectName('card')
    layout=QVBoxLayout(frame); layout.setContentsMargins(22,20,22,20); layout.setSpacing(14)
    if title: layout.addWidget(label(title,'cardTitle'))
    return frame,layout


def table(headers):
    widget=QTableWidget(0,len(headers)); widget.setHorizontalHeaderLabels(headers)
    widget.verticalHeader().hide(); widget.setShowGrid(False); widget.setAlternatingRowColors(False)
    widget.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
    widget.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
    widget.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
    widget.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
    widget.verticalHeader().setDefaultSectionSize(43)
    return widget


def row(*widgets):
    layout=QHBoxLayout(); layout.setSpacing(12)
    for widget in widgets:
        if widget is None: layout.addStretch()
        else: layout.addWidget(widget)
    return layout


class Metric(QFrame):
    def __init__(self,title):
        super().__init__(); self.setObjectName('card')
        layout=QVBoxLayout(self); layout.setContentsMargins(20,17,20,17)
        layout.addWidget(label(title.upper(),'eyebrow'))
        self.value=label('—','metric'); layout.addWidget(self.value)

    def set(self,value):
        self.value.setText(str(value))
