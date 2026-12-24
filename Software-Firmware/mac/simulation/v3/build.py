"""Constants for the included offline experiment."""
from pathlib import Path
import json,hashlib,sys
import numpy as np
from xml.etree import ElementTree as et
import mujoco as mj

ROOT=Path(__file__).resolve().parent
P=np.array([[0.,0.,0.],[-81.5897045,8.6932933529,392.4817928143],[-150,0,392.389468885],[-127.42239392,5.03409158675,148.3897583277]])
END=np.array([[-113.989527,105.941806],[-40.25,92.460256],[-120.620295,122.2]])
