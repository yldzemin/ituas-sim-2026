"""Yarismalarin puanlama kurallari. Kapilarin ve noktalarin yeri parkurun YAML dosyasindan gelir; yeni cizim cikinca
yalnizca o dosya degisir. Yeni yarisma: Judge'dan bir sinif turetip JUDGES'e ekleyin."""
from ..course import Icmtc, Njord, Teknofest
from ..judge import Referee
from ..world import course_of
from .icmtc import judge_icmtc
from .njord import judge_njord
from .teknofest import TeknofestJudge

JUDGES = {Icmtc: judge_icmtc, Njord: judge_njord, Teknofest: TeknofestJudge}         # parkur -> hakemi yapan


def referee(config, folder):
    """Ayarlarda secili parkurun hakemi; parkur yoksa None. folder: sim_files/worlds"""
    course = course_of(config, folder)
    return Referee(course, JUDGES[type(course)]) if course is not None else None
