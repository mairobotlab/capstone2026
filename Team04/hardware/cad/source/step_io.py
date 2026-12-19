"""STEPCAF named leaf import for OCP8.0.1; preserves assembly placements."""
from pathlib import Path
import json,itertools,math
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.collections import Sequence_TDF_Label
from OCP.TDF import TDF_Label
from OCP.TDataStd import TDataStd_Name
from OCP.TopLoc import TopLoc_Location
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.BRepCheck import BRepCheck_Analyzer

def read_parts(path):
 r=STEPCAFControl_Reader();r.SetNameMode(True)
 d=TDocStd_Document(TCollection_ExtendedString('MASCOT'))
 if int(r.ReadFile(str(path)))!=1 or not r.Transfer(d):raise RuntimeError('STEP read/transfer failed')
 s=XCAFDoc_DocumentTool.ShapeTool_s(d.Main()); labels=Sequence_TDF_Label();s.GetFreeShapes(labels)
 parts=[]
 def name(l):
  n=TDataStd_Name()
  return n.Get().ToExtString() if l.FindAttribute(TDataStd_Name.GetID_s(),n) else '?'
 def walk(l,loc,trail):
  if s.IsReference_s(l):
   ref=TDF_Label();s.GetReferredShape_s(l,ref)
   return walk(ref,loc.Multiplied(s.GetLocation_s(l)),trail)
  n=name(l);trail=trail+[n]
  if s.IsAssembly_s(l):
   ch=Sequence_TDF_Label();s.GetComponents_s(l,ch)
   for i in range(1,ch.Length()+1):walk(ch.Value(i),loc,trail)
  else:
   sh=s.GetShape_s(l).Moved(loc);bb=Bnd_Box();BRepBndLib.AddOptimal_s(sh,bb,False,False)
   gp=GProp_GProps();BRepGProp.VolumeProperties_s(sh,gp)
   parts.append({'name':n,'path':'/'.join(trail),'shape':sh,'bounds':[bb.GetXMin(),bb.GetYMin(),bb.GetZMin(),bb.GetXMax(),bb.GetYMax(),bb.GetZMax()],'volume':gp.Mass(),'valid':BRepCheck_Analyzer(sh).IsValid()})
 for i in range(1,labels.Length()+1):walk(labels.Value(i),TopLoc_Location(),[])
 return parts
