"""Control surface cases in the existing desktop suite, using its native firmware fixture."""
import csv
import json
from copy import deepcopy
from pathlib import Path
import tempfile
from PySide6.QtWidgets import QLabel,QProgressBar
from perpetual_app.surface_dialog import SurfaceDialog
from perpetual_app.surfaces import control_description
from perpetual_app.flight_data import load_flight
from perpetual_app.controller import Controller
from perpetual_app.dialogs import ChannelDialog
from perpetual_app.window import MainWindow


def check_surfaces(app,wait,native):
    backend=native(); controller=Controller(lambda _:backend,lambda:[]); controller.timer.stop()
    window=MainWindow(controller); window.show(); app.processEvents()
    try:
        controller.connect_port('SURFACES_FIXTURE'); wait(lambda:controller.state.base is not None and not controller.state.foreground)
        s=controller.state; page=window.settings_page; config=window.configuration_page
        base=s.base.clone()
        assert not page.surfaces_enabled.isChecked() and page.surfaces_save.text()=='Salvato'
        assert config.surface_button.isHidden()
        warning=page.surfaces_enabled.parentWidget().findChild(QLabel,'controlWarning').text()
        assert 'implementare' in warning and '0%' in warning
        page.surfaces_enabled.setChecked(True); assert page.surfaces_save.isEnabled()
        assert config.surface_button.isHidden() # Pending edits do not enable the device setting.
        page.surfaces_save.click(); wait(lambda:not s.foreground)
        assert s.surfaces['enabled'] and backend.request('config surfaces')['enabled']
        assert not config.surface_button.isHidden()
        assert page.surfaces_save.text()=='Salvato' and not page.surfaces_save.isEnabled()
        blocked=SurfaceDialog(window,base)
        assert not blocked.channels[0].isEnabled() and 'assegnato' in blocked.channels[0].text()
        blocked.reject()
        plan=base.clone()
        for r in plan.rules: r['outputs']=[a for a in r['outputs'] if not (a['kind']=='servo' and a['channel']==1)]
        plan.surfaces=dict(channel_mask=1,conditions=[dict(type='phase',phase='68')])
        controller.edit_plan(plan)
        assert not page.surfaces_enabled.isEnabled() # Device settings wait for the plan transaction.
        assert config.channels_table.item(4,2).text()=='Superfici di controllo'
        assert 'Chiuso 0%' in config.channels_table.item(4,1).text()
        item=config.rules_tree.topLevelItem(0); assert item.text(0)=='Superfici di controllo' and 'continuo' in item.text(1)
        editor=SurfaceDialog(window,plan)
        assert editor.channels[0].isChecked() and editor.channels[0].isEnabled() and not hasattr(editor,'delay')
        editor.reject()
        calibration=ChannelDialog(window,'servo',1,plan.servos[0],s.capabilities,surface=True)
        captions=[w.text() for w in calibration.findChildren(QLabel)]
        assert any('Riposo' in text and '0%' in text for text in captions)
        assert any('Escursione massima' in text and '100%' in text for text in captions)
        # Identical positions are refused in the servo window, with the reason.
        calibration.sliders['initial_us'].setValue(1500); calibration.sliders['final_us'].setValue(1500)
        calibration._confirm()
        assert calibration.result()==0 and not calibration.feedback.isHidden() and 'uguali (1500 µs)' in calibration.feedback.text()
        assert calibration.feedback.objectName()=='servoError' # Shown in red.
        calibration.sliders['final_us'].setValue(1600); calibration._confirm()
        assert calibration.result()==1 and calibration.result_value()['final_us']==1600
        controller.validate(apply=True); wait(lambda:not s.foreground)
        assert not s.error and not s.dirty and s.base.surfaces['channel_mask']==1
        config.rules_tree.setCurrentItem(config.rules_tree.topLevelItem(0)); config.remove_rule()
        assert s.local.surfaces['channel_mask']==0 and s.dirty
        controller.edit_plan(s.base.clone())
        assert window.dashboard_page.servo_selection[0].isVisible() and 'Superfici di controllo' in window.dashboard_page.servo_selection[0].text()
        assert window.dashboard_page.surface_summary.isHidden() and not window.dashboard_page.surface_summary.text()
        # No live control state on the Dashboard, even during an armed run.
        s.surface_status=dict(active=True,channel_mask=1,flags=3,failed_conditions=0,opening_pct=[37.5,None,None,None])
        s.status['arming_state']='armed'; window.render()
        assert window.dashboard_page.surface_summary.isHidden() and not window.dashboard_page.surface_summary.text()
        assert not window.dashboard_page.prepare_servos_button.parentWidget().findChildren(QProgressBar)
        s.status['arming_state']='disarmed'; s.surface_status['active']=False; window.render()
        controller.save_surfaces(False); wait(lambda:not s.foreground)
        assert not s.error and not s.surfaces['enabled'] and s.base.surfaces['channel_mask']==1
        assert config.surface_button.isHidden()
        assert not window.dashboard_page.servo_selection[0].isEnabled() and window.dashboard_page.servo_states[0].text()=='disabilitato'
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'surfaces.csv'
            with path.open('w',newline='',encoding='utf-8') as stream:
                writer=csv.writer(stream)
                writer.writerow(['t_us','z_est','vz_est','state',*[f'surface_{i}_pct' for i in range(1,5)],'surface_flags','surface_failed_conditions','surface_channel_mask'])
                for time,opening,flags,failed,phase in ((0,0,5,1,0),(6000,0,261,1,2),(6035,0,5,1,2),(8000,25,3,0,6),(10000,70,3,0,6),(15000,0,5,1,3),(20000,0,17,0,7)):
                    writer.writerow([time*1000,30,10,phase,opening,'','','',flags,failed,1])
            path.with_suffix('.json').write_text(json.dumps(dict(sensor_mode=1,configuration=dict(rules=[],surfaces=dict(channel_mask=1,conditions=[dict(kind=0,phase_mask=64)])),calibration=dict(bistage=True,surfaces_enabled=True,surface_law_version=1))),encoding='utf-8')
            controller.open_flight(path); wait(lambda:not s.foreground)
            assert not s.error
            flights=window.recorded_flights_page; window.navigate(3); app.processEvents()
            assert not flights.surface_card.isHidden() and flights.surface_conditions.rowCount()==1
            assert flights.layout().indexOf(flights.surface_card)==flights.layout().indexOf(flights.flight_motion.parentWidget())+1
            assert flights.layout().indexOf(flights.surface_card)<flights.layout().indexOf(flights.flight_rates.parentWidget())
            assert flights.flight_surfaces.fixed_range==(0,100) and len(flights.flight_surfaces.curves)==1
            assert flights.flight_surfaces.rows[4][1]==70
            assert flights.surface_conditions.columnCount()==1 and flights.surface_conditions.item(0,0).text()=='Fase: COAST 2'
            assert len(s.flight['surfaces']['transitions'])==6 # Raw history still drives the plot's control intervals.
            assert control_description(9)[0]=='Chiusura di sicurezza' and 'Kalman' in control_description(9)[1]
            assert control_description(257)[0]=='Inibito' # Unknown context must not be described as the bistage velocity check.
            recorded=s.flight
            disabled=deepcopy(recorded); disabled['metadata']['calibration']['surfaces_enabled']=False
            controller._complete(controller._epoch,0,'Apertura volo locale',dict(flight=disabled),None)
            assert disabled['surfaces']['channel_mask']==1 and flights.surface_card.isHidden()
            unspecified=deepcopy(recorded); del unspecified['metadata']['calibration']['surfaces_enabled']
            controller._complete(controller._epoch,0,'Apertura volo locale',dict(flight=unspecified),None)
            assert flights.surface_card.isHidden()
            controller._complete(controller._epoch,0,'Apertura volo locale',dict(flight=recorded),None)
            assert not flights.surface_card.isHidden() and not s.surfaces['enabled'] # Use this flight's saved setting, not the connected board's current setting.
            # A flight downloaded before v0.1.1 names the same data "airbrakes": it loads identically.
            legacy=Path(directory)/'legacy.csv'
            legacy.write_text(path.read_text(encoding='utf-8').replace('surface_','airbrake_'),encoding='utf-8')
            legacy.with_suffix('.json').write_text(json.dumps(dict(sensor_mode=1,configuration=dict(rules=[],airbrakes=dict(channel_mask=1,conditions=[dict(kind=0,phase_mask=64)])),calibration=dict(bistage=True,airbrakes_enabled=True,airbrake_law_version=1))),encoding='utf-8')
            old,new=load_flight(legacy),load_flight(path)
            assert old['surfaces']==new['surfaces'] and old['metadata']==new['metadata']
            out=Path('.pio/ui-surfaces'); out.mkdir(parents=True,exist_ok=True)
            flights.surface_card.grab().save(str(out/'recorded.png'))
        window.navigate(4); app.processEvents(); page.surfaces_enabled.parentWidget().grab().save(str(out/'settings.png'))
        window.navigate(1); app.processEvents(); config.grab().save(str(out/'configuration.png'))
        window.navigate(0); app.processEvents(); window.grab().save(str(out/'dashboard.png'))
        assert backend.request('config surfaces')['enabled'] is False
        backend.request('config reset'); assert backend.request('config surfaces')['enabled'] is False
    finally:
        controller.disconnect(); wait(controller.can_close)
        window._allow_close=True; window.close(); app.processEvents(); controller.shutdown()
