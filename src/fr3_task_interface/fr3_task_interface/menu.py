"""Turkish terminal menu for planning and Gazebo task execution."""
import argparse
from pathlib import Path

from .inventory import InventoryError, cell_key, parse_cell
from .storage import StateStore
from .objects import CATALOG, describe
from .simulation import run_prepared


def show_inventory(inventory):
    print('\nRAF PLANI — satır 1 en üstte; sütun numaraları simülasyonla aynı.')
    reserved = inventory.reservations()
    for shelf in (1, 2):
        print(f'\nRaf {shelf}                 Sütun 1        Sütun 2')
        for row in range(1, 5):
            labels = []
            for col in (1, 2):
                key = cell_key(shelf, row, col)
                cell = inventory.data['cells'][key]
                label = {'empty': 'BOŞ', 'unknown': 'BELİRSİZ'}.get(cell['state'])
                if cell['state'] == 'occupied':
                    label = inventory.data['objects'][cell['object_id']]['label']
                labels.append(label + (' *' if key in reserved else ''))
            print(f'  Satır {row}               {labels[0]:<15}{labels[1]:<15}')
    print('\n* Bir göreve ayrıldı; hazırlanmış olması taşındığı anlamına gelmez.')
    if inventory.data['needs_reconciliation']:
        print('Aktarım sonucu belirsiz: yeni görev için fiziksel durum doğrulanmalı.')


def show_tasks(inventory):
    tasks = [t for t in inventory.data['tasks'] if t['status'] == 'prepared']
    if not tasks:
        print('Hazır görev yok.')
    for i, task in enumerate(tasks, 1):
        label = inventory.data['objects'][task['object_id']]['label']
        print(f"{i}. {label}: {task['source']} → {task['target']}  [{task['id']}]")
    return tasks


def show_objects(inventory):
    print('Raf planındaki nesne tanımları')
    for key, cell in inventory.data['cells'].items():
        if cell['state'] == 'occupied':
            print(f"{key}: {describe(inventory.data['objects'][cell['object_id']])}")


def prepare(store, source, target):
    src, dst = parse_cell(source, 1), parse_cell(target, 2)
    task = store.update(lambda inventory: inventory.prepare(src, dst))
    print(f"Görev hazırlandı: {src} → {dst}\nGörev kimliği: {task['id']}")
    print('Robot çalıştırılmadı; doluluk değişmedi.')


def interactive(store, *, headless=False, reuse_shelf_route=False):
    print('RAF GÖREVLERİ — bilinen nesnelerle Gazebo simülasyonu')
    print('Raf kaydı, hazırlanan görevleri ve tamamlanan Gazebo aktarım sonuçlarını gösterir.')
    while True:
        print('\n1 Raf planı | 2 Görev hazırla | 3 Hazır görevler | 4 Görev iptal | 5 Dışa aktar')
        print('6 Nesne bilgileri | 7 Nesne tanımı değiştir | 8 Tek görev çalıştır | 9 Tüm hazır görevleri çalıştır | 0 Çık')
        print(f"10 Raf yolunu yeniden kullan ({'açık' if reuse_shelf_route else 'kapalı'})")
        try:
            choice = input('Seçim: ').strip()
            if choice == '0':
                return
            if choice == '1':
                show_inventory(store.read())
            elif choice == '2':
                source = input('Raf 1 kaynak bölme (ör. r3c1): ')
                target = input('Raf 2 hedef bölme (ör. r2c2): ')
                prepare(store, source, target)
            elif choice == '3':
                show_tasks(store.read())
            elif choice == '4':
                tasks = show_tasks(store.read())
                if not tasks:
                    continue
                print('Vazgeçmek için hiçbir şey yazmadan Enter’a bas.')
                selection = input('İptal edilecek görev numarası: ').strip()
                if not selection:
                    continue
                if not selection.isdigit() or not 1 <= int(selection) <= len(tasks):
                    raise InventoryError('Listedeki bir görev numarasını gir.')
                task_id = tasks[int(selection) - 1]['id']
                store.update(lambda inventory: inventory.cancel(task_id))
                print('Görev iptal edildi; bölmeler serbest bırakıldı.')
            elif choice == '5':
                default = store.path.with_name('requests.json')
                print(f'Varsayılan kayıt yeri: {default}')
                path = input('Buraya kaydetmek için Enter; farklı yer için .json ile biten dosya yolu: ').strip()
                destination = Path(path).expanduser().resolve() if path else default
                count = store.export_requests(destination)
                print(f'{count} hazır görev kaydedildi: {destination}')
                print('Robot çalıştırılmadı.')
            elif choice == '6':
                show_objects(store.read())
            elif choice == '7':
                print('Yalnızca raf planındaki tanım değişir; simülasyondaki nesne değişmez.')
                cell = parse_cell(input('Raf 1 bölme (ör. r1c2): '), 1)
                keys = list(CATALOG)
                for i, key in enumerate(keys, 1):
                    print(f'{i}. {describe(CATALOG[key])}')
                selection = input('Nesne numarası (vazgeçmek için Enter): ').strip()
                if not selection:
                    continue
                if not selection.isdigit() or not 1 <= int(selection) <= len(keys):
                    raise InventoryError('Listedeki bir nesne numarasını gir.')
                store.update(lambda inventory: inventory.set_object_definition(cell, keys[int(selection) - 1]))
                print('Raf planındaki nesne tanımı güncellendi; robot çalıştırılmadı.')
            elif choice == '8':
                tasks = show_tasks(store.read())
                if not tasks:
                    continue
                selection = input('Çalıştırılacak görev numarası (vazgeçmek için Enter): ').strip()
                if not selection:
                    continue
                if not selection.isdigit() or not 1 <= int(selection) <= len(tasks):
                    raise InventoryError('Listedeki bir görev numarasını gir.')
                run_prepared(store, tasks[int(selection) - 1]['id'], headless=headless,
                             reuse_shelf_route=reuse_shelf_route)
            elif choice == '9':
                run_prepared(store, headless=headless, reuse_shelf_route=reuse_shelf_route)
            elif choice == '10':
                reuse_shelf_route = not reuse_shelf_route
            else:
                print('0–10 arasında bir seçim yap.')
        except (InventoryError, OSError) as error:
            print(f'İşlem yapılmadı: {error}')


def main(argv=None):
    parser = argparse.ArgumentParser(description='Raf 1 → raf 2 görev hazırlığı ve Gazebo simülasyonu.')
    parser.add_argument('--state', type=Path,
                        default=Path.home() / '.local/share/fr3_task_interface/state.json')
    parser.add_argument('--profile', choices=['cubes', 'mixed'],
                        help='yalnızca yeni kayıt için başlangıç nesne dağılımı')
    parser.add_argument('--headless', action='store_true', help='Gazebo penceresi açmadan çalıştır')
    parser.add_argument('--reuse-shelf-route', action='store_true',
                        help='sağ kolun denetlenmiş raf yörüngesini yeniden kullan')
    action = parser.add_mutually_exclusive_group()
    action.add_argument('--status', action='store_true')
    action.add_argument('--prepare', nargs=2, metavar=('KAYNAK', 'HEDEF'))
    action.add_argument('--list', action='store_true')
    action.add_argument('--cancel', metavar='GOREV_KIMLIGI')
    action.add_argument('--export', type=Path, metavar='JSON_DOSYASI')
    action.add_argument('--run', metavar='GOREV_KIMLIGI')
    action.add_argument('--run-all', action='store_true', help='tüm hazır görevleri tek Gazebo oturumunda çalıştır')
    action.add_argument('--live', action='store_true', help='Gazebo açıkken yeni görev seç')
    args = parser.parse_args(argv)
    store = StateStore(args.state, initial_profile=args.profile)
    try:
        if args.status:
            show_inventory(store.read())
        elif args.prepare:
            prepare(store, *args.prepare)
        elif args.list:
            show_tasks(store.read())
        elif args.cancel:
            store.update(lambda inventory: inventory.cancel(args.cancel))
            print('Görev iptal edildi.')
        elif args.export:
            count = store.export_requests(args.export)
            print(f'{count} hazır görev kaydedildi: {args.export.expanduser().resolve()}')
        elif args.live:
            from .live import run_live
            run_live(store, show_inventory, headless=args.headless,
                     reuse_shelf_route=args.reuse_shelf_route)
        elif args.run or args.run_all:
            run_prepared(store, args.run, headless=args.headless, reuse_shelf_route=args.reuse_shelf_route)
        else:
            store.read()
            interactive(store, headless=args.headless, reuse_shelf_route=args.reuse_shelf_route)
    except (InventoryError, OSError) as error:
        print(f'İşlem yapılmadı: {error}')
        return 2
    except (KeyboardInterrupt, EOFError):
        print('\nÇıkıldı. Kaydedilmiş görevler korunuyor.')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
