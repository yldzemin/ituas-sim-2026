"""Scripts menusunun arkasi: calistirilabilir dosyalari bulur ve nasil calistirilacaklarini bilir (Qt gerekmez)

Yeni bir dosya turu icin Script'ten bir sinif turetip en alttaki KINDS listesine ekleyin.
"""
import hashlib
import os
import re
import shutil
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_prefix

from .launcher import FOLDER

TEMPLATES = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'templates')
BUILDS = os.path.join(FOLDER, 'derleme')


class Script:
    """Calistirilabilir bir dosya. key: arguman ve pencerelerin saklandigi ad"""
    COMMENT = '#'

    def __init__(self, path):
        self.path = self.key = str(path)
        self.name, self.folder = os.path.basename(self.path), os.path.dirname(self.path)

    def command(self, arguments):
        raise NotImplementedError

    def about(self):
        """Dosyanin basindaki aciklama"""
        lines = []
        for line in self._text().splitlines():
            line = line.strip()
            if line.startswith('#!') or not line and not lines:
                continue
            if not line.startswith(self.COMMENT):
                break
            lines.append(line.lstrip(self.COMMENT).strip())
        return '\n'.join(lines).strip()

    def _text(self):
        try:
            with open(self.path, encoding='utf-8', errors='replace') as f:
                return f.read(200_000)
        except OSError:
            return ''


class PythonScript(Script):
    # Bastaki yorum ve bos satirlar tek tek atlanir; her satir tek bicimde eslestigi icin uzun dosyada da hizlidir
    DOCSTRING = re.compile(r'(?:[ \t]*(?:#[^\n]*)?\n)*[ \t]*[rR]?("""|\'\'\')(.*?)\1', re.S)

    def command(self, arguments):
        return ['python3', self.path, *arguments]

    def about(self):
        found = self.DOCSTRING.match(self._text())
        return found[2].strip() if found else super().about()


class ShellScript(Script):
    def command(self, arguments):
        return ['bash', self.path, *arguments]


class CppScript(Script):
    """Tek dosyalik C++ programi: degismisse once derlenir, CMakeLists.txt'e eklemek gerekmez"""
    COMMENT = '//'
    BUILD = '''set -e
mkdir -p "$(dirname "$2")"
[ "$2/script" -nt "$3" ] || echo "Derleniyor…"
cmake -S "$1" -B "$2" -DSOURCE="$3" "-DPACKAGES=$4" > "$2.log" 2>&1 || { cat "$2.log"; exit 1; }
cmake --build "$2" -- -s --no-print-directory
exec "$2/script" "${@:5}"'''

    def command(self, arguments):
        # CMake onbellegi TEMPLATES'e de baglidir; onun yeri colcon'un kurulum duzenine gore degisir
        mark = hashlib.md5(f'{TEMPLATES}\n{self.path}'.encode()).hexdigest()[:8]
        folder = f'{Path(self.path).stem}-{mark}'
        return ['bash', '-c', self.BUILD, 'bash', TEMPLATES, os.path.join(BUILDS, folder), self.path,
                ';'.join(self.packages()), *arguments]

    def packages(self):
        """#include satirlarindan gereken paketler"""
        names = re.findall(r'^\s*#\s*include\s*[<"](\w+)/', self._text(), re.M)
        return [n for n in dict.fromkeys(names) if n in ('opencv2', 'Eigen') or self._installed(n)]

    @staticmethod
    def _installed(name):
        try:
            return bool(get_package_prefix(name))
        except (PackageNotFoundError, ValueError):
            return False


class Program(Script):
    """Calisma alanindaki bir paketin programi (ros2 run paket program). Kaynagi degismisse once derlenir"""
    BUILD = '''cd "$1" && echo "Kaynak değişmiş, $2 derleniyor…" && colcon build $3 --packages-select "$2" \\
&& source install/local_setup.bash && exec "${@:4}"'''

    def __init__(self, workspace, package, source, path):
        super().__init__(path)
        self.workspace, self.package, self.source = workspace, package, source
        self.key, self.folder = f'{package}/{self.name}', workspace.root

    def command(self, arguments):
        run = [self.path, *arguments]
        if not self.workspace.stale(self.package, self.source):
            return run
        layout = '--merge-install' if self.workspace.merged else ''
        return ['bash', '-c', self.BUILD, 'bash', self.workspace.root, self.package, layout, *run]

    def about(self):
        return f'{self.package} paketinin programı'


class TypedCommand(Script):
    """Panele elle yazilan komut"""

    def __init__(self, text, folder):
        super().__init__('')
        self.key = self.name = text
        self.folder = folder

    def command(self, arguments):
        return ['bash', '-c', self.key]


KINDS = {'.py': PythonScript, '.sh': ShellScript, '.cpp': CppScript}


class Workspace:
    """Panelin calistigi colcon calisma alani; kaynaklar bulunamazsa root None'dir"""
    INTERNAL = ('sim_control', 'water_physics')                # programlarini simulasyon kendisi baslatir

    def __init__(self, prefix=None):
        try:
            above = Path(prefix or get_package_prefix('sim_files')).parents
        except PackageNotFoundError:
            above = ()
        self.root = next((str(p) for p in above if (p / 'src').is_dir() and (p / 'install').is_dir()), None)

    @property
    def merged(self):
        try:
            return Path(self.root, 'install', '.colcon_install_layout').read_text().strip() == 'merged'
        except OSError:
            return False

    def sources(self):
        """{paket adi: kaynak klasoru}"""
        found = {}
        for folder, inside, files in os.walk(os.path.join(self.root, 'src')) if self.root else ():
            if 'package.xml' in files:
                name = re.search(r'<name>\s*([\w-]+)\s*</name>', Path(folder, 'package.xml').read_text(errors='replace'))
                if name:
                    found[name[1]] = folder
            if 'package.xml' in files or 'COLCON_IGNORE' in files:
                inside.clear()
            inside[:] = [d for d in inside if not d.startswith('.')]
        return found

    def programs(self):
        out = []
        for package, source in sorted(self.sources().items()):
            prefix = os.path.join(self.root, 'install', '' if self.merged else package)
            folder = os.path.join(prefix, 'lib', package)
            if package in self.INTERNAL or not os.path.isdir(folder):
                continue
            paths = [os.path.join(folder, n) for n in sorted(os.listdir(folder)) if not n.startswith('.')]
            out += [Program(self, package, source, p) for p in paths if os.path.isfile(p) and os.access(p, os.X_OK)]
        return out

    def stale(self, package, source):
        """Kaynak, son basarili derlemeden sonra degismis mi"""
        mark = Path(self.root, 'build', package, 'colcon_build.rc')
        try:
            if mark.read_text().strip() != '0':
                return True
            built = mark.stat().st_mtime
            return any(os.stat(os.path.join(folder, name)).st_mtime > built
                       for folder, _, files in os.walk(source) for name in files if '__pycache__' not in folder)
        except OSError:
            return True

    def wrap(self, command):
        """Komutu calisma alaninin guncel ortaminda calistirir; panel acildiktan sonra derlenen paketler de bulunur"""
        setup = os.path.join(self.root or '', 'install', 'local_setup.bash')
        if self.root is None or not os.path.isfile(setup):
            return command
        return ['bash', '-c', 'source "$0" && exec "$@"', setup, *command]


class ScriptCatalog:
    """Listede gorunenler: basic_scripts, kullanicinin ekledigi klasorler ve calisma alanindaki programlar"""

    def __init__(self, workspace=None, folders=()):
        self.workspace, self.folders = workspace or Workspace(), list(folders)

    @property
    def home(self):
        """Yeni scriptlerin yazildigi klasor"""
        source = self.workspace.sources().get('sim_files')
        return os.path.join(source, 'basic_scripts') if source else None

    def groups(self):
        """[(baslik, klasor ya da None, [Script])]"""
        out, names = [], set()
        for folder in dict.fromkeys(filter(None, [self.home, *self.folders])):
            title = os.path.basename(folder)
            try:
                paths = [os.path.join(folder, n) for n in sorted(os.listdir(folder))]
            except OSError:                   # silinmis ya da okuma izni yok; digerleri yine listelensin
                title, paths = f'{title} (açılamıyor)', []
            scripts = [KINDS[Path(p).suffix](p) for p in paths if Path(p).suffix in KINDS and os.path.isfile(p)]
            names.update(Path(s.name).stem for s in scripts)
            out.append((title, folder, scripts))
        programs = [p for p in self.workspace.programs() if Path(p.name).stem not in names]
        return out + ([('Paketlerdeki programlar', None, programs)] if programs else [])

    def create(self, name):
        """Sablondan yeni bir Python scripti yazar, yolunu verir"""
        name = name.strip()
        name = name if name.endswith('.py') else name + '.py'
        if not re.fullmatch(r'[\w-]+\.py', name):
            raise ValueError('Ad yalnızca harf, rakam, tire ve alt çizgi içerebilir.')
        if not self.home:
            raise ValueError('Çalışma alanının src klasörü bulunamadı.')
        path = os.path.join(self.home, name)
        if os.path.exists(path):
            raise ValueError(f'{name} zaten var.')
        shutil.copyfile(os.path.join(TEMPLATES, 'script.py'), path)
        return path
