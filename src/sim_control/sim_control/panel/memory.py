"""Panelin duzeni: acik topic pencereleri, 3B gorunumde secilenler, script argumanlari

Panel kapanirken yazilir, acilirken okunur. Simulasyon ayarlari burada degil, son_ayarlar.yaml dosyasindadir.
"""
import json
import os

from ..launcher import FOLDER

PATH = os.path.join(FOLDER, 'panel.json')


def load():
    try:
        with open(PATH, encoding='utf-8') as f:
            state = json.load(f)
    except (OSError, ValueError):
        return {}
    return state if isinstance(state, dict) else {}


def save(state):
    """Yarim yazilmis dosya kalmasin diye once yanina yazar"""
    os.makedirs(FOLDER, exist_ok=True)
    with open(PATH + '.yeni', 'w', encoding='utf-8') as f:
        json.dump(state, f, ensure_ascii=False, indent=1)
    os.replace(PATH + '.yeni', PATH)


def restored(make, saved):
    """make(saved) ile sayfayi kurar; kayit bozuksa ya da eski bir surumdense varsayilan haliyle acar"""
    if saved:
        try:
            return make(saved)
        except (KeyError, TypeError, ValueError, AttributeError, IndexError):
            pass
    return make(None)
