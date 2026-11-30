"""Select the native Linux renderer (ADR-0021)."""

BACKENDS = ('auto', 'software')

SOFTWARE_ENV = {
    'LIBGL_ALWAYS_SOFTWARE': '1',
    'MESA_LOADER_DRIVER_OVERRIDE': 'swrast',
    'GALLIUM_DRIVER': 'llvmpipe',
}


def select_gui_render_env(backend='auto'):
    """Keep the system driver, or explicitly force Mesa software rendering."""
    backend = (backend or 'auto').lower()
    if backend not in BACKENDS:
        raise ValueError('未知 gui_render_backend=%r（可用：%s）'
                         % (backend, ' | '.join(BACKENDS)))
    return dict(SOFTWARE_ENV) if backend == 'software' else {}


def describe(backend, env):
    """Human-readable backend summary for the launch log."""
    actual = 'software' if env == SOFTWARE_ENV else 'system-default'
    return 'gui_render_backend=%s -> %s' % (backend, actual)
