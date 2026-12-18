"""Planning-only object definitions. Bounding dimensions are in metres, in object axes."""
import copy
import math


CATALOG = {
    'cube40': {'label': 'Küp', 'shape': 'cube', 'dimensions_m': [0.04, 0.04, 0.04]},
    'prism60': {'label': 'Prizma', 'shape': 'cuboid', 'dimensions_m': [0.06, 0.04, 0.035]},
    'cylinder40': {'label': 'Silindir', 'shape': 'cylinder', 'dimensions_m': [0.04, 0.04, 0.06]},
}
MIXED = ('cube40', 'prism60', 'cylinder40', 'cube40',
         'prism60', 'cylinder40', 'cube40', 'prism60')


def validate_object(spec):
    if not isinstance(spec, dict) or not isinstance(spec.get('label'), str) or not spec['label'].strip():
        raise ValueError('Nesne etiketi geçersiz.')
    shape, dims = spec.get('shape'), spec.get('dimensions_m')
    if shape not in ('cube', 'cuboid', 'cylinder'):
        raise ValueError('Nesne türü küp, dikdörtgen prizma veya silindir olmalı.')
    if (not isinstance(dims, list) or len(dims) != 3 or
            any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in dims)):
        raise ValueError('Üç boyut da metre cinsinden pozitif ve sonlu olmalı.')
    if shape == 'cube' and not (math.isclose(dims[0], dims[1]) and math.isclose(dims[1], dims[2])):
        raise ValueError('Küpün üç kenarı eşit olmalı.')
    if shape == 'cylinder' and not math.isclose(dims[0], dims[1]):
        raise ValueError('Dik silindirde X ve Y boyutları aynı çapı belirtmeli.')


def definition(key):
    if key not in CATALOG:
        raise ValueError('Nesne katalogda bulunamadı.')
    return copy.deepcopy(CATALOG[key])


def transfer_profile(spec):
    validate_object(spec)
    for profile, model in CATALOG.items():
        if spec['shape'] == model['shape'] and spec['dimensions_m'] == model['dimensions_m']:
            return profile
    raise ValueError('Bu nesnenin boyutları katalogdaki aktarım profillerinden biriyle uyuşmuyor.')


def geometry(spec):
    validate_object(spec)
    x, y, z = spec['dimensions_m']
    if spec['shape'] == 'cylinder':
        return {'type': 'cylinder', 'radius_m': x / 2, 'height_m': z, 'axis': 'z'}
    return {'type': 'box', 'size_m': [x, y, z]}


def describe(spec):
    validate_object(spec)
    dims = spec['dimensions_m']
    if spec['shape'] == 'cylinder':
        return f"{spec['label']}: çap {dims[0] * 1000:g} mm, yükseklik {dims[2] * 1000:g} mm"
    return f"{spec['label']}: " + ' × '.join(f'{v * 1000:g}' for v in dims) + ' mm (X × Y × Z)'
