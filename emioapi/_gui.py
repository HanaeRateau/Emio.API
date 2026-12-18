from typing import Final, Tuple
from types import SimpleNamespace
from multiprocessing import get_context, set_executable
import os
import sys

import dearpygui.dearpygui as dpg
import cv2 as cv
import numpy as np

from emioapi._logging_config import emiologger

def _configure_spawn_executable():
    python_executable = None
    if sys.platform == "win32":
        python_executable = os.path.join(sys.prefix, "python.exe")
    if sys.platform == "darwin":
        python_executable = os.path.join(sys.prefix, "bin", "python")

    if python_executable and os.path.isfile(python_executable):
        set_executable(python_executable)

def _gui_process_worker(shared_state, ready_event):
    gui = EmioAPIGUI()
    gui._camera_feed_window = gui._CameraFeedWindow(
        shared_state.parameters,
        save_requested=shared_state.save_requested,
        stop_requested=shared_state.stop,
    )
    ready_event.set()
    gui.run_loop(shared_state)


class _GUIProcessHandle:
    def __init__(self, process):
        self._process = process

    def is_running(self):
        return self._process.is_alive()


class _ProcessCameraFeedWindow:
    def __init__(self, shared_state, save_callback):
        self.shared_state = shared_state
        self.trackbarParams = shared_state.parameters
        self.save_callback = save_callback

    def set_frames(self, rgb, depth, mask, hsv):
        self.shared_state.frames.value = (rgb, depth, mask, hsv)
        self.shared_state.frame_version.value += 1
        if self.shared_state.save_requested.value:
            self.shared_state.save_requested.value = False
            if self.save_callback is None:
                emiologger.warning("Parameters not saved. No callback given at init.")
            else:
                self.save_callback()

    def close(self):
        self.shared_state.stop.value = True


class EmioAPIGUI():
    """
        This class is used to create a GUI for the Emio API. 
        The GUI can run in a separate process, with camera frames sent to it from the caller.
        It uses DearPyGui to create a window that displays the camera feed and allows the user to adjust parameters using trackbars.
        The camera feed is displayed in tabs, and the user can switch between different camera feeds if multiple cameras are connected.
        You need to feed the camera frames to the GUI using the `set_frames` method of the `_CameraFeedWindow` class returned by the `add_camera_feed` method of this class.

        Note: Only one instance of this class can be created per process. This is because DearPyGui does not support multiple contexts in the same process. If you need to create multiple camera feed windows, you can use the `add_camera_feed` method of this class to create additional windows in the same context.
    """	

    TAG_MAINWINDOW:Final[str] = "MainWindow"
    TAG_DEPTHTEXTURE:Final[str] = "texture_depth"
    TAG_RGBTEXTURE:Final[str] = "texture_rgb"
    TAG_HSVTEXTURE:Final[str] = "texture_hsv"
    TAG_MASKTEXTURE:Final[str] = "texture_mask"
    TEXTUREWIDTH:Final[int] = 640
    TEXTUREHEIGHT:Final[int] = 480

    _TIMEOUT_THREAD: Final[int]=5
    
    windowCount = 0
    main_window = None
    gui = SimpleNamespace(gui_handle=None, gui_thread=None)

    @staticmethod
    def start_in_thread(trackbarParams={}, save_callback=None):
        from threading import Thread
        from time import time, sleep

        def _gui_worker(result: SimpleNamespace, trackbarParams={}, save_callback=None):
            result.gui_handle = EmioAPIGUI()
            emiologger.debug(f"Starting EmioAPIGUI inside a thread.")
            result.gui_handle.run_loop()

        if EmioAPIGUI.windowCount==0:
            EmioAPIGUI.gui.gui_thread = Thread(target=_gui_worker, daemon=True, args=(EmioAPIGUI.gui, trackbarParams, save_callback))
            EmioAPIGUI.gui.gui_thread.start()
            startime = time()
            while not EmioAPIGUI.gui.gui_handle:
                if time()-startime < EmioAPIGUI._TIMEOUT_THREAD:
                    emiologger.info(f"Waiting for thread {EmioAPIGUI.gui.gui_thread} to start")
                    sleep(0.5)
                else:
                    raise TimeoutError("Could not open EmioAPIGUI thread in time.")
            emiologger.debug(f"Started EmioAPIGUI inside a thread {EmioAPIGUI.gui.gui_thread}.")
        else:
            emiologger.warning(f"EmioAPIGUI thread is already running in a thread.")

        return EmioAPIGUI.gui

    @staticmethod
    def start_in_process(trackbarParams={}, save_callback=None):
        if EmioAPIGUI.gui.gui_thread is None:
            _configure_spawn_executable() # check and set the python executable on windows to the correct one
            context = get_context("spawn")
            manager = context.Manager()
            shared_state = SimpleNamespace(
                frames=manager.Value("i", (None, None, None, None)),
                frame_version=manager.Value("i", 0),
                parameters=manager.dict(trackbarParams),
                save_requested=manager.Value("b", False),
                stop=manager.Value("b", False),
            )
            ready_event = context.Event()
            process = context.Process(
                target=_gui_process_worker,
                args=(shared_state, ready_event),
                daemon=True,
            )
            try:
                process.start()
            except Exception:
                manager.shutdown()
                raise
            if not ready_event.wait(timeout=EmioAPIGUI._TIMEOUT_THREAD):
                if process.is_alive():
                    process.terminate()
                    process.join()
                manager.shutdown()
                raise TimeoutError("Could not open EmioAPIGUI process in time.")

            EmioAPIGUI.gui.gui_thread = process
            EmioAPIGUI.gui.gui_handle = _GUIProcessHandle(process)
            EmioAPIGUI.gui.manager = manager
            EmioAPIGUI.gui.shared_state = shared_state
            EmioAPIGUI.gui.mode = "process"
            emiologger.debug(f"Started EmioAPIGUI inside a process {EmioAPIGUI.gui.gui_thread}.")
        else:
            emiologger.warning("EmioAPIGUI is already running.")

        return EmioAPIGUI.gui
    

    @staticmethod
    def add_camera_feed(trackbarParams={}, save_callback=None):
        if getattr(EmioAPIGUI.gui, "mode", None) == "process":
            if not EmioAPIGUI.gui.gui_thread.is_alive():
                raise RuntimeError("EmioAPIGUI process is not running.")
            if EmioAPIGUI.windowCount:
                raise RuntimeError("Only one camera feed is supported in process mode.")

            shared_state = EmioAPIGUI.gui.shared_state
            shared_state.parameters.update(trackbarParams)
            EmioAPIGUI.windowCount += 1
            return _ProcessCameraFeedWindow(shared_state, save_callback)

        return EmioAPIGUI._CameraFeedWindow(trackbarParams, save_callback)
    

    def __init__(self):
        self._camera_feed_window = None
        self._last_frame_version = -1
        try:
            if EmioAPIGUI.windowCount==0:
                dpg.create_context()
                dpg.create_viewport(title="Camera Feed", width=1150, height=780, resizable=False)
                dpg.setup_dearpygui()
                EmioAPIGUI.main_window = dpg.add_window(tag=EmioAPIGUI.TAG_MAINWINDOW, no_title_bar=True)
                dpg.add_tab_bar(tag="TAG_TABBAR", parent=EmioAPIGUI.main_window)
                dpg.show_viewport()
                dpg.set_primary_window(EmioAPIGUI.TAG_MAINWINDOW, True)
                self.context_exists = True
        except Exception as e:
            emiologger.error(str(e))
            raise(e)
    

    def run_loop(self, shared_state=None):
        while self.is_running() and not (shared_state and shared_state.stop.value):
            if shared_state is not None:
                frame_version = shared_state.frame_version.value
                if self._camera_feed_window is not None and frame_version != self._last_frame_version:
                    self._camera_feed_window.set_frames(*shared_state.frames.value)
                    self._last_frame_version = frame_version
            dpg.render_dearpygui_frame()

        emiologger.debug("Closing GUI...")
        self.context_exists = False 
        dpg.destroy_context()
        emiologger.warning("EmioAPIGUI is closed but EmioAPI is still running")


    def is_running(self):
         return dpg.is_dearpygui_running() if self.context_exists else False


    class _CameraFeedWindow():
        """
        This class is used to create a camera feed window that displays the video feed from a camera
        It displays four frames: RGB, Depth, Mask and HSV.
        The class also creates trackbars for the parameters passed in the trackbarParams dictionary."""

        def __init__(self, trackbarParams={}, save_callback=None, label="", save_requested=None, stop_requested=None):
            self.window_id = str(EmioAPIGUI.windowCount)
            self.window_label = label if label else f"Window {self.window_id}"
            self.window_tag = f"{self.window_label}_{self.window_id}"

            emiologger.debug(f"Creating CameraFeedWindow {self.window_label} with tag {self.window_tag}")

            self.default_param = trackbarParams.copy()
            self.trackbarParams = trackbarParams
            self.trackbars = {}

            self.images_scale = 0.6

            self.save_callback = save_callback
            self.save_requested = save_requested
            self.stop_requested = stop_requested


            # Textures for camera frames
            with dpg.texture_registry(show=False):
                blank_data = np.zeros((EmioAPIGUI.TEXTUREWIDTH * EmioAPIGUI.TEXTUREHEIGHT * 4,), dtype=np.float32)
                dpg.add_dynamic_texture(width=EmioAPIGUI.TEXTUREWIDTH, height=EmioAPIGUI.TEXTUREHEIGHT, default_value=blank_data, tag=EmioAPIGUI.TAG_RGBTEXTURE+self.window_id)
                dpg.add_dynamic_texture(width=EmioAPIGUI.TEXTUREWIDTH, height=EmioAPIGUI.TEXTUREHEIGHT, default_value=blank_data, tag=EmioAPIGUI.TAG_DEPTHTEXTURE+self.window_id)
                dpg.add_dynamic_texture(width=EmioAPIGUI.TEXTUREWIDTH, height=EmioAPIGUI.TEXTUREHEIGHT, default_value=blank_data, tag=EmioAPIGUI.TAG_MASKTEXTURE+self.window_id)
                dpg.add_dynamic_texture(width=EmioAPIGUI.TEXTUREWIDTH, height=EmioAPIGUI.TEXTUREHEIGHT, default_value=blank_data, tag=EmioAPIGUI.TAG_HSVTEXTURE+self.window_id)

            # Tab window
            with dpg.tab(label=self.window_label, parent="TAG_TABBAR"):
                with dpg.child_window(no_scroll_with_mouse=True, no_scrollbar=True):
                    # params
                    with dpg.child_window(width=300):
                        if self.trackbarParams:
                            for key, val in self.trackbarParams.items():
                                dpg.add_text(default_value=str(key))
                                dpg.add_slider_int(tag=f"TAG_SLIDER{self.window_id}_{key}",min_value=0, max_value=255, default_value=val, callback=self.on_change)
                            with dpg.group(horizontal=True):
                                dpg.add_button(label="Save Params", callback=self.save_params)
                                dpg.add_button(label="Reset Params", callback=self.reset_params)
                            with dpg.group(horizontal=True):
                                dpg.add_button(label="Close", callback=lambda: dpg.delete_item(self.window_tag) or dpg.stop_dearpygui(), tag=f"TAG_CLOSEBUTTON{self.window_id}")
                                with dpg.tooltip(f"TAG_CLOSEBUTTON{self.window_id}"):
                                    dpg.add_text("Close the window but Emio.API keeps running")
                                dpg.add_button(label="Close & Stop", callback=self.stop_api, tag=f"TAG_QUITBUTTON{self.window_id}")
                                with dpg.tooltip(f"TAG_QUITBUTTON{self.window_id}"):
                                    dpg.add_text("Close the window and stop Emio.API")

                    # frames
                    width, height = self.image_size
                    origin = (316, 8)
                    with dpg.child_window(label="RGB Frame", pos=origin, width=width, height=height+62):
                        dpg.add_text(default_value="RGB")
                        dpg.add_image(EmioAPIGUI.TAG_RGBTEXTURE+self.window_id, label="RGB", width=width, height=height)
                    with dpg.child_window(label="Depth Frame", pos=(origin[0]+width+16, origin[1]), width=width, height=height+62):
                        dpg.add_text(default_value="Depth")
                        dpg.add_image(EmioAPIGUI.TAG_DEPTHTEXTURE+self.window_id, width=width, height=height)
                    with dpg.child_window(label="Mask Frame", pos=(origin[0], origin[1]+height+35), width=width, height=height+62):
                        dpg.add_text(default_value="Mask")
                        dpg.add_image(EmioAPIGUI.TAG_MASKTEXTURE+self.window_id, width=width, height=height)
                    with dpg.child_window(label="HSV Frame", pos=(origin[0]+width+16, origin[1]+height+35), width=width, height=height+62):
                        dpg.add_text(default_value="HSV")
                        dpg.add_image(EmioAPIGUI.TAG_HSVTEXTURE+self.window_id, width=width, height=height)

            EmioAPIGUI.windowCount += 1


        @property
        def image_size(self) -> Tuple[int, int]:
            return (self.images_scale * EmioAPIGUI.TEXTUREWIDTH, self.images_scale*EmioAPIGUI.TEXTUREHEIGHT)
        

        def reset_params(self):
            for key, _ in self.trackbarParams.items():
                dpg.set_value(f"TAG_SLIDER{self.window_id}_{key}", self.default_param[key])
                self.trackbarParams[key] = self.default_param[key]


        def save_params(self):
            if self.save_requested is not None:
                self.save_requested.value = True
                return
            if self.save_callback is None:
                emiologger.warning("Parameters not  saved. No callback given at init.")
            else:
                self.save_callback()

        def stop_api(self, sender=None, app_data=None, user_data=None):
            if self.stop_requested is not None:
                self.stop_requested.value = True
            dpg.stop_dearpygui()
            if self.stop_requested is None:
                sys.exit(0)


        def on_change(self, sender_data, app_data):
            for key, _ in self.trackbarParams.items():
                self.trackbarParams[key] = int(dpg.get_value(f"TAG_SLIDER{self.window_id}_{key}"))


        def set_frames(self, rgb, depth, mask, hsv):
                if rgb is not None:
                    dpg.set_value(EmioAPIGUI.TAG_RGBTEXTURE+self.window_id, np.ascontiguousarray(cv.cvtColor(rgb, cv.COLOR_BGR2RGBA), dtype=np.float32)/255)
                if depth is not None:
                    dpg.set_value(EmioAPIGUI.TAG_DEPTHTEXTURE+self.window_id, np.ascontiguousarray(cv.cvtColor(depth, cv.COLOR_BGR2RGBA), dtype=np.float32)/255)
                if mask is not None:
                    dpg.set_value(EmioAPIGUI.TAG_MASKTEXTURE+self.window_id, np.ascontiguousarray(cv.cvtColor(mask, cv.COLOR_BGR2RGBA), dtype=np.float32)/255)
                if hsv is not None:
                    dpg.set_value(EmioAPIGUI.TAG_HSVTEXTURE+self.window_id, np.ascontiguousarray(cv.cvtColor(hsv, cv.COLOR_BGR2RGBA), dtype=np.float32)/255)


        def close(self):
            dpg.delete_item(self.window_tag)