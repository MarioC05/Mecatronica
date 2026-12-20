"""Modo examen: activa el IR, recupera el cero guardado y registra lo que pasa (19/12/2026)."""
from eltronico_common.examen import decide, news


def state(**overrides):
    base = {'armed': False, 'message': 'listo',
            'cero_ir': {'configured': False, 'saved_zero': True, 'preview_zero': True},
            'ir': {'enabled': False, 'trace': []}}
    base.update(overrides)
    return base


def test_examen_recovers_the_zero_and_enables_ir_with_retries():
    memory = {}
    assert decide(state(), 0.0, memory) == [('leg_zero', {'action': 'recover'}), ('ir_toggle', {})]
    assert decide(state(), 1.0, memory) == []                       # sin repetir enseguida
    assert decide(state(), 2.5, memory) == [('ir_toggle', {})]      # el IR cada 2 s
    assert decide(state(), 5.5, memory)[0] == ('leg_zero', {'action': 'recover'})


def test_examen_does_nothing_when_ready_or_moving():
    ready = state(cero_ir={'configured': True, 'saved_zero': True}, ir={'enabled': True, 'trace': []})
    assert decide(ready, 0.0, {}) == []
    moving = state(armed=True, ir={'enabled': True, 'trace': []})
    assert decide(moving, 0.0, {}) == []                            # no toca el cero con motores armados
    assert decide({}, 0.0, {}) == []


def test_examen_logs_messages_and_new_remote_buttons_once():
    memory = {}
    first = news(state(ir={'enabled': True, 'trace': ['BTN_2 | 2 recibido']}), memory)
    assert first == ['servidor: listo', 'mando: BTN_2 | 2 recibido']
    again = news(state(ir={'enabled': True, 'trace': ['BTN_2 | 2 recibido', 'BTN_PLAY | iniciado']}), memory)
    assert again == ['mando: BTN_PLAY | iniciado']
    assert news(state(ir={'enabled': True, 'trace': ['BTN_2 | 2 recibido', 'BTN_PLAY | iniciado']}), memory) == []


def test_launch_files_load():
    import importlib.util
    from pathlib import Path
    for name in ('examen.launch.py', 'bridges.launch.py'):
        path = Path(__file__).resolve().parents[1] / 'launch' / name
        spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        assert module.generate_launch_description().entities


def test_examen_log_ignores_changing_numbers():
    memory = {}
    assert news(state(message='VUELTA 1: PCA2 faltan 60° | rumbo +0.0°'), memory)
    assert news(state(message='VUELTA 1: PCA2 faltan 47° | rumbo -1.5°'), memory) == []
    assert news(state(message='Parada desde el mando IR.'), memory) == ['servidor: Parada desde el mando IR.']
