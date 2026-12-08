from gui import RobotApp

if __name__ == "__main__":
    app = RobotApp()
    app.protocol("WM_DELETE_WINDOW", app.on_closing)
    app.mainloop()