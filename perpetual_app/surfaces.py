"""Control surface presentation for recorded-flight inspection."""
from .configuration import decode_condition
from .flight_data import phase_name
from .i18n import t

COLORS=('#187f73','#3c70b8','#b46a35','#9161b0')


def channels(mask): return [i+1 for i in range(4) if mask & (1<<i)]


def recorded_conditions(configuration,bistage=False):
    conditions=[]
    for raw in configuration.get('surfaces',{}).get('conditions',[]):
        condition=decode_condition(raw)
        if condition['type']=='phase': condition['phase']=t(' or ').join(phase_name(i,bistage) for i in range(8) if raw['phase_mask'] & (1<<i)) or '—'
        conditions.append(condition)
    return conditions
