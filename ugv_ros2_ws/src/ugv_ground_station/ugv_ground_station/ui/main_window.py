from PySide6.QtWidgets import QMainWindow, QTabWidget, QVBoxLayout, QWidget


class MainWindow(QMainWindow):
    def __init__(self, panels, recording_widget=None):
        super().__init__()
        self.setWindowTitle("UGV · Telemetry")
        self.resize(1080, 620)
        tabs = QTabWidget()
        tabs.setDocumentMode(True)
        tabs.setTabBarAutoHide(True)
        for title, panel in panels:
            tabs.addTab(panel, title)
        body = QWidget()
        layout = QVBoxLayout(body)
        layout.addWidget(tabs, 1)
        if recording_widget is not None:
            layout.addWidget(recording_widget)
        self.setCentralWidget(body)

    STYLE = """
            QWidget { background: #101820; color: #dce5ed; font: 14px 'Inter', sans-serif; }
            QFrame#card { background: #16222e; border: 1px solid #344557; border-radius: 6px; }
            QLabel { background: transparent; padding: 3px; }
            QLabel#section { font-size: 20px; font-weight: bold; }
            QLabel#number { font: 21px monospace; }
            QPushButton, QSpinBox { background: #263849; padding: 6px; border: 1px solid #50677b; }
            QPushButton:checked { background: #644c27; }
        """
