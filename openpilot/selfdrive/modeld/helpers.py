import sys
import time
from pathlib import Path

from openpilot.common.hardware import AGNOS
from openpilot.common.hardware.usb import CHESTNUT_USB_PRODUCT, USB_DEVICES_PATH, is_chestnut_usb_id
from dragonpilot.selfdrive.modeld.big_model import store as big_model

MODELS_DIR = Path(__file__).resolve().parent / 'models'


def modeld_pkl_path(chestnut: bool):
  if chestnut:
    # dp - the picked big model, compiled on this device (dragonpilot/selfdrive/modeld/big_model).
    # When none is selected yet, auto-pick a usable one so an eGPU that is present just works
    # instead of falling back to the small model.
    model_id = big_model.ready_model()
    if model_id is None:
      from openpilot.common.params import Params
      model_id = big_model.auto_select(Params())
    if model_id is None:
      raise FileNotFoundError("no compiled big model is available")
    return big_model.pkl_path(model_id)
  return MODELS_DIR / 'driving_tinygrad.pkl'

def load_oob(path, chestnut=False):
  from tinygrad import Context
  device = 'USB+AMD:LLVM' if chestnut else 'QCOM' if AGNOS else 'METAL' if sys.platform == 'darwin' else 'CPU:LLVM'
  with Context(DEV=device):
    from tinygrad_repo.examples.openpilot.helpers import load_pickle
    return load_pickle(path, out_of_band=True)

def chestnut_present() -> bool:
  for d in USB_DEVICES_PATH.glob("*"):
    try:
      usb_id = (int((d / "idVendor").read_text(), 16), int((d / "idProduct").read_text(), 16))
      product = (d / "product").read_text().strip()
      if is_chestnut_usb_id(*usb_id) and product == CHESTNUT_USB_PRODUCT:
        return True
    except Exception:
      pass
  return False

def wait_for_chestnut(timeout: float = 10.) -> None:
  # the cable is detected before chestnut enumerates
  st = time.monotonic()
  while not chestnut_present():
    if time.monotonic() - st > timeout:
      raise TimeoutError("chestnut did not enumerate")
    time.sleep(0.1)

def chestnut_compiled() -> bool:
  # dp - a big model can drive once any compiled one is available (selected or auto-picked). Without
  # this an eGPU that is plugged in but has nothing selected would keep CHESTNUT=False and modeld
  # would never even try the big model.
  if big_model.ready_model() is not None:
    return True
  return big_model.auto_select() is not None
