#!/usr/bin/env python3
"""Zeigt, welches /dev/videoX welche Kamera ist.

    python3 find_cameras.py          # Liste aller Kameras (ohne interne Intel-IPU-Knoten)
    python3 find_cameras.py --all    # auch interne Knoten
    python3 find_cameras.py --test   # zusätzlich je ein Bild lesen (prüft, ob das Gerät wirklich Bilder liefert)
    python3 find_cameras.py --show   # Live-Bild jeder Kamera nacheinander anzeigen (Taste: weiter, q: Ende)

Die Nummer /dev/videoX kann sich nach dem Umstecken ändern. Der Pfad unter /dev/v4l/by-id/ bleibt gleich:
den als camera_device verwenden.
"""
import argparse
import glob
import os
import re

INTERNAL = re.compile(r'IPU\d? ISYS|unicam|bcm2835|rpivid|rp1-cfe|pispbe|Loopback', re.IGNORECASE)


def read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return ''


def stable_paths():
    """/dev/videoX -> stabiler Pfad (by-id, sonst by-path)."""
    names = {}
    for folder in ('/dev/v4l/by-path', '/dev/v4l/by-id'):  # by-id gewinnt
        for link in glob.glob(os.path.join(folder, '*')):
            names[os.path.realpath(link)] = link
    return names


def devices(show_all):
    stable = stable_paths()
    result = []
    for sys_dir in sorted(glob.glob('/sys/class/video4linux/video*'), key=lambda p: int(re.sub(r'\D', '', p) or 0)):
        node = '/dev/' + os.path.basename(sys_dir)
        name = read(os.path.join(sys_dir, 'name'))
        if not show_all and INTERNAL.search(name):
            continue
        index = read(os.path.join(sys_dir, 'index'))  # 0 = Bildstrom, 1 = meist nur Metadaten
        usb = os.path.basename(os.path.realpath(os.path.join(sys_dir, 'device')))
        result.append({'node': node, 'name': name, 'index': index, 'usb': usb, 'stable': stable.get(node, '')})
    return result


def grab(node):
    import cv2
    cap = cv2.VideoCapture(node, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            return None, 'lässt sich nicht öffnen'
        for _ in range(5):  # erste Bilder sind oft leer/dunkel
            ok, frame = cap.read()
        if not ok or frame is None:
            return None, 'liefert keine Bilder (Metadaten-Knoten oder belegt)'
        h, w = frame.shape[:2]
        return frame, f'Bild {w}x{h} ok'
    finally:
        cap.release()


def show(cams):
    import cv2
    for cam in cams:
        cap = cv2.VideoCapture(cam['node'], cv2.CAP_V4L2)
        if not cap.isOpened():
            continue
        title = f"{cam['node']}  {cam['name']}  (Taste: weiter, q: Ende)"
        print(f"zeige {cam['node']} ...")
        key = -1
        while key == -1:
            ok, frame = cap.read()
            if not ok:
                break
            cv2.imshow(title, frame)
            key = cv2.waitKey(30)
        cap.release()
        cv2.destroyAllWindows()
        if key in (ord('q'), 27):
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--all', action='store_true', help='auch interne Kamera-Knoten (Intel IPU usw.) zeigen')
    parser.add_argument('--test', action='store_true', help='von jedem Gerät ein Bild lesen')
    parser.add_argument('--show', action='store_true', help='Live-Bild jeder Kamera anzeigen')
    args = parser.parse_args()

    cams = devices(args.all)
    if not cams:
        print('Keine Kamera gefunden (USB-Kabel? Rechte auf /dev/video*? Im Container: Gerät durchgereicht?)')
        return
    for cam in cams:
        kind = 'Bildstrom' if cam['index'] == '0' else ('Metadaten' if cam['index'] else '?')
        line = f"{cam['node']:<14} {cam['name']:<40} [{kind}, USB {cam['usb']}]"
        if args.test:
            line += '  -> ' + grab(cam['node'])[1]
        print(line)
        if cam['stable']:
            print(f"{'':14} fester Pfad: {cam['stable']}")

    video = [c for c in cams if c['index'] == '0']
    if video:
        best = video[0]
        print(f"\nFür die Navigation:\n  ros2 launch petoi_nav navigation.launch.py camera_device:={best['stable'] or best['node']}")
    if args.show:
        show(video or cams)


if __name__ == '__main__':
    main()
