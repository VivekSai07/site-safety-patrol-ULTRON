// German / English words for the dashboard. Plain language for people on site: no robot or software terms.
// German is the default; the choice is kept in localStorage under the same keys as before.
const I18N = {
  de: {
    'app.name': 'ULTRON', 'lang.toggle': 'Sprache', 'theme.toggle': 'Hell oder dunkel', 'site.pick': 'Baustelle wählen',
    'tab.ladders': 'Leitern', 'tab.robot': 'Roboter', 'tab.history': 'Verlauf', 'tabs': 'Ansicht',
    'foot': 'Der Roboter schaut nur. Eine befähigte Person prüft und gibt jede Leiter frei.',
    // connection and mode
    'mode.none': 'Noch keine Runde', 'mode.live': 'Roboter ist live', 'mode.sim': 'Testlauf am Computer',
    'mode.done': 'Letzte Runde fertig um {t}', 'mode.done.sim': 'Testlauf am Computer, fertig um {t}',
    'sim.result': 'Testlauf am Computer: Das Ergebnis kommt aus der Simulation, nicht von einem echten Roboter.', 'mode.offline': 'Keine Verbindung zum Server', 'mode.loading': 'Lädt …',
    'past': 'Du siehst eine ältere Runde: {d}, {t}', 'past.back': 'Zur neuesten',
    // plan controls
    'plan.label': 'Plan der Baustelle mit den Leitern und dem Roboter', 'plan.big': 'Plan größer zeigen', 'plan.small': 'Liste wieder zeigen',
    'plan.in': 'Näher heran', 'plan.out': 'Weiter weg', 'plan.fit': 'Ganze Baustelle zeigen', 'plan.start': 'Startpunkt',
    'plan.robot': 'Roboter', 'plan.cancel': 'Abbrechen', 'plan.done': 'Fertig',
    // ladder states
    'st.FLAGGED': 'Nicht benutzen', 'st.MANUAL_REVIEW': 'Prüfen lassen', 'st.AUTOMATED_PASS': 'Kein Schaden gesehen', 'st.INSPECTING': 'Wird gerade geprüft',
    'title.FLAGGED': 'Diese Leiter nicht benutzen', 'title.MANUAL_REVIEW': 'Diese Leiter prüfen lassen',
    'title.AUTOMATED_PASS': 'Kein Schaden gesehen', 'title.INSPECTING': 'Wird gerade geprüft',
    'say.FLAGGED': 'Leiter wegräumen und der Aufsicht Bescheid sagen.',
    'say.FLAGGED.parts': 'Schaden an: {x}. Leiter wegräumen und der Aufsicht Bescheid sagen.',
    'say.sticker': 'Die Prüfplakette ist abgelaufen.',
    'say.MANUAL_REVIEW': 'Der Roboter konnte nicht genug sehen. Vor dem Benutzen von der Aufsicht ansehen lassen.',
    'say.MANUAL_REVIEW.parts': 'Der Roboter konnte {x} nicht gut sehen. Vor dem Benutzen von der Aufsicht ansehen lassen.',
    'say.AUTOMATED_PASS': 'Der Roboter hat keinen Schaden gesehen. Die Aufsicht prüft trotzdem und gibt sie frei.',
    'say.INSPECTING': 'Der Roboter schaut sich diese Leiter gerade an.',
    'was': 'In der Runde davor: {x}',
    'ladder': 'Leiter {n}', 'ladder.tag': 'Schild {id}', 'ladder.kind': 'Leiter',
    'kind.LEANING_SINGLE': 'Anlegeleiter', 'kind.A_FRAME_STEPLADDER': 'Stehleiter',
    'asc.Anlegeleiter': 'Anlegeleiter', 'asc.Stehleiter': 'Stehleiter', 'asc.Mehrzweckleiter': 'Mehrzweckleiter',
    'asc.Schiebeleiter': 'Schiebeleiter', 'asc.Podestleitern': 'Podestleiter', 'asc.Seilzugleiter': 'Seilzugleiter',
    'asc.Steckleiter': 'Steckleiter', 'asc.Tritt': 'Tritt', 'asc.Sonstige': 'Leiter',
    'checked.at': 'geprüft {d} um {t}', 'open.FLAGGED': 'Noch nicht weggeräumt', 'open.MANUAL_REVIEW': 'Noch nicht angesehen',
    // ladder list
    'list.summary': 'Letzte Runde: {d}, {t}.', 'list.count': 'Der Roboter hat {n} Leitern geprüft.', 'list.count1': 'Der Roboter hat 1 Leiter geprüft.',
    'list.bad': '{n} dürfen nicht benutzt werden.', 'list.bad1': '1 darf nicht benutzt werden.',
    'list.running': 'Laufende Runde, seit {t}.', 'list.empty': 'Der Roboter hat auf dieser Runde noch keine Leiter gefunden.',
    'list.noround': 'Auf dieser Baustelle gab es noch keine Runde. Sobald der Roboter losläuft, erscheinen hier die Leitern.',
    // ladder detail
    'back.ladders': 'Leitern', 'back.round': 'Runde {t}', 'photo': 'Foto vom Roboter', 'photo.n': 'Foto vom Roboter, {i} von {n}',
    'photo.big': 'Foto größer zeigen', 'photo.pick': 'Foto {i}', 'photo.none': 'Noch kein Foto.',
    'act.took': 'Ich habe sie weggeräumt', 'act.took.done': 'Weggeräumt', 'act.seen': 'Erledigt, Aufsicht weiß Bescheid', 'act.seen.done': 'Erledigt',
    'act.show': 'Auf dem Plan zeigen', 'act.report': 'Bericht zum Drucken', 'act.failed': 'Hat nicht geklappt. Bitte noch einmal.',
    'over.time': 'Diese Leiter über die Zeit', 'looked': 'Was der Roboter angeschaut hat', 'sticker': 'Prüfplakette',
    'sticker.OVERDUE': 'abgelaufen', 'sticker.VALID': 'gültig', 'sticker.OK': 'gültig', 'sticker.MISSING': 'fehlt', 'sticker.UNREADABLE': 'nicht lesbar',
    'sticker.due': 'fällig {d}',
    'res.OK': 'In Ordnung', 'res.DEFECT': 'Beschädigt', 'res.UNKNOWN': 'Nicht sicher', 'res.NOT_CHECKED': 'Von Hand prüfen', 'res.PENDING': 'Kommt noch',
    'g.holme': 'Holme (Seitenteile)', 'g.sprossen': 'Sprossen und Stufen', 'g.spreiz': 'Spreizsicherung', 'g.beschlag': 'Gelenke und Beschläge',
    'g.fuesse': 'Füße', 'g.zubehoer': 'Zubehör', 'g.kennzeichnung': 'Schild und Anleitung',
    'gs.holme': 'die Holme', 'gs.sprossen': 'die Sprossen', 'gs.spreiz': 'die Spreizsicherung', 'gs.beschlag': 'die Gelenke',
    'gs.fuesse': 'die Füße', 'gs.zubehoer': 'das Zubehör', 'gs.kennzeichnung': 'das Schild', 'and': 'und',
    // robot tab
    'robot.name': 'Roboterhund', 'robot.sees': 'Was der Roboter sieht', 'robot.depth': 'Abstandsbild',
    'robot.depth.cap': 'Farben zeigen den Abstand', 'robot.depth.near': 'Nah', 'robot.depth.far': 'Etwa 8 m weg',
    'robot.cam.wait': 'Warte auf das Kamerabild …', 'robot.cam.big': 'Kamerabild größer zeigen', 'robot.depth.big': 'Abstandsbild größer zeigen',
    'robot.cam.note': 'Kamera, {t}', 'robot.depth.note': 'Gelb ist nah, lila ist weit weg',
    'robot.none': 'Der Roboter ist gerade nicht unterwegs.',
    'rs.base': 'Am Startpunkt', 'rs.return': 'Fährt zurück zum Startpunkt', 'rs.inspect': 'Schaut sich eine Leiter an',
    'rs.round': 'Ist auf seiner Runde', 'rs.done': 'Runde fertig um {t}', 'rs.since': 'Stand {t}',
    'robot.control': 'Roboter steuern', 'robot.off.rec': 'Das ist eine Aufzeichnung. Der Roboter lässt sich von hier nicht steuern.',
    'robot.off': 'Die Steuerung ist auf diesem Bildschirm aus.',
    'robot.alert': 'Problem mit dem Roboter', 'robot.alert.ack': 'Gesehen',
    'c.goal': 'Roboter irgendwo hinschicken', 'c.goal.sub': 'Auf den Plan tippen und in Blickrichtung ziehen',
    'c.goal.hint': 'Auf den Plan tippen, wo der Roboter hin soll. Zum Drehen in Blickrichtung ziehen.',
    'c.block': 'Bereich sperren', 'c.block.sub': 'Eine Linie ziehen, über die der Roboter nicht darf',
    'c.block.hint': 'Punkte quer über die Tür tippen, bis in beide Wände. Doppelt tippen oder Fertig beendet.',
    'c.unblock': 'Eine Sperrlinie entfernen', 'c.unblock.sub': 'Die Linie auf dem Plan antippen',
    'c.unblock.hint': 'Die Sperrlinie antippen, die weg soll.', 'c.clear': 'Alle Sperrlinien entfernen',
    'c.clear.confirm': 'Alle Sperrlinien entfernen? Der Roboter darf dann überall hin.',
    'c.unblock.confirm': 'Sperrlinie {n} entfernen? Der Roboter darf dann dort durch.',
    'c.line.short': 'Eine Linie braucht mindestens zwei Punkte.', 'c.line.failed': 'Die Linie wurde nicht gespeichert.',
    'c.line.saved': 'Sperrlinie gespeichert.', 'c.line.removed': 'Sperrlinie {n} entfernt.', 'c.lines.removed': 'Alle Sperrlinien entfernt.',
    'c.line.loose': 'Linie {n} endet nicht an einer Wand. Bis in die Wand ziehen, sonst kommt der Roboter vorbei.',
    'c.lines': '{n} Sperrlinien', 'c.lines1': '1 Sperrlinie',
    'c.explore.start': 'Umschauen lassen', 'c.explore.start.sub': 'Der Roboter erkundet die Baustelle selbst',
    'c.explore.finish': 'Umschauen beenden', 'c.explore.pause': 'Anhalten', 'c.explore.resume': 'Weitermachen',
    'c.refused': 'Geht gerade nicht', 'c.refused.exploring': 'Der Roboter schaut sich gerade um. Erst anhalten.',
    'c.refused.pausing': 'Der Roboter hält gerade an. Kurz warten.', 'c.goal.failed': 'Das Ziel wurde nicht geschickt.',
    'goal.SENT': 'Ziel geschickt', 'goal.ACCEPTED': 'Fährt hin', 'goal.SUCCEEDED': 'Angekommen', 'goal.FAILED': 'Kommt nicht hin', 'goal.CANCELED': 'Abgebrochen',
    'ex.STARTING': 'Startet …', 'ex.EXPLORING': 'Schaut sich um', 'ex.PAUSING': 'Hält an …', 'ex.PAUSED': 'Angehalten',
    'ex.RESUMING': 'Macht weiter …', 'ex.FINISHING': 'Hört auf …', 'ex.MAPPED': 'Plan ist fertig', 'ex.FAILED': 'Hat nicht geklappt',
    // history
    'h.intro': 'Alle Runden auf dieser Baustelle, die neueste oben.', 'h.empty': 'Auf dieser Baustelle gab es noch keine Runde.',
    'h.latest': 'Neueste', 'h.running': 'Läuft', 'h.took': '{n} Leitern in {m} Min. geprüft', 'h.took1': '1 Leiter in {m} Min. geprüft',
    'h.none': 'Keine Leiter geprüft', 'h.back': 'Verlauf', 'h.round.done': 'Der Roboter ist zurück am Startpunkt.',
    'h.round.run': 'Diese Runde läuft gerade.', 'h.ladders': 'Leitern in dieser Runde',
    'h.files': 'Zum Herunterladen', 'h.f.ladders': 'Leiterliste (Tabelle)', 'h.f.checks': 'Prüflisten (Tabelle)',
    'h.f.objects': 'Gefundene Dinge (Tabelle)', 'h.f.all': 'Alle Daten (JSON)',
    'h.other': 'Andere Prüflisten', 'h.other.none': 'Für diese Runde gibt es keine anderen Prüflisten.',
    'h.person': '{n} Punkte prüft nur eine Person', 'h.person.all': 'Diese Liste prüft nur eine Person.',
    'h.found': 'Was der Roboter noch gefunden hat', 'h.found.none': 'Sonst nichts gefunden.', 'h.notfound': 'Nicht gesehen:',
    'h.nodetector': 'kann der Roboter nicht erkennen', 'h.confirmed': 'bestätigt', 'h.unconfirmed': 'nicht sicher',
    'h.minutes': 'Min.', 'today': 'Heute', 'yesterday': 'Gestern',
    'ans.ja': 'Ja', 'ans.nein': 'Nein', 'ans.offen': 'Offen', 'ans.nicht_gefunden': 'Nicht gesehen', 'ans.kein_detektor': 'Nicht erkennbar', 'ans.person': 'Person',
    'kind.fire_extinguisher': 'Feuerlöscher', 'kind.fire_hydrant': 'Wandhydrant', 'kind.fire_alarm': 'Feuermelder',
    'kind.first_aid_kit': 'Verbandkasten', 'kind.first_aid_notice': 'Aushang Erste Hilfe', 'kind.escape_plan': 'Fluchtplan',
    'kind.escape_sign': 'Fluchtwegschild', 'kind.escape_route': 'Fluchtweg', 'kind.emergency_light': 'Notlicht',
    'kind.gas_cylinder': 'Gasflasche', 'kind.scaffold': 'Gerüst', 'kind.dust_extractor': 'Entstauber', 'kind.person': 'Person',
    // viewer, errors
    'act.sheet': 'Ganzes Prüfblatt', 'sheet.title': 'Kontrollblatt Leitern und Tritte', 'sheet.of': 'Blatt {n} · Prüfung {a}–{b}',
    'sheet.item': 'Prüfpunkt', 'sheet.result': '8. Kontrollergebnis', 'sheet.proposal': 'Aussondern (Vorschlag)',
    'sheet.release': 'Ergebnis und Freigabe: nur Sachkundiger', 'sheet.pdf': 'Dieses Blatt als PDF', 'res.N_A': 'Entfällt',
    'v.done': 'Fertig', 'err.load': 'Der Server antwortet nicht. Läuft das Dashboard noch?', 'err.retry': 'Neu laden',
    'err.round': 'Diese Runde konnte nicht geladen werden.', 'err.ladder': 'Zu dieser Leiter gibt es keine Daten.',
  },
  en: {
    'app.name': 'ULTRON', 'lang.toggle': 'Language', 'theme.toggle': 'Light or dark', 'site.pick': 'Choose site',
    'tab.ladders': 'Ladders', 'tab.robot': 'Robot', 'tab.history': 'History', 'tabs': 'View',
    'foot': 'The robot only looks. A supervisor still checks and releases every ladder.',
    'mode.none': 'No round yet', 'mode.live': 'Robot is live', 'mode.sim': 'Test run on the computer',
    'mode.done': 'Last round finished at {t}', 'mode.done.sim': 'Computer test run, finished at {t}',
    'sim.result': 'Computer test run: this result comes from the simulation, not a real robot.', 'mode.offline': 'No connection to the server', 'mode.loading': 'Loading …',
    'past': 'Showing an earlier round: {d}, {t}', 'past.back': 'Back to latest',
    'plan.label': 'Plan of the site with the ladders and the robot', 'plan.big': 'Make the plan bigger', 'plan.small': 'Show the list again',
    'plan.in': 'Zoom in', 'plan.out': 'Zoom out', 'plan.fit': 'Show the whole site', 'plan.start': 'Start point',
    'plan.robot': 'Robot', 'plan.cancel': 'Cancel', 'plan.done': 'Done',
    'st.FLAGGED': 'Do not use', 'st.MANUAL_REVIEW': 'Have it checked', 'st.AUTOMATED_PASS': 'No damage seen', 'st.INSPECTING': 'Being checked',
    'title.FLAGGED': 'Do not use this ladder', 'title.MANUAL_REVIEW': 'Have this ladder checked',
    'title.AUTOMATED_PASS': 'No damage seen', 'title.INSPECTING': 'Being checked',
    'say.FLAGGED': 'Take the ladder away and tell your supervisor.',
    'say.FLAGGED.parts': 'Damage on: {x}. Take the ladder away and tell your supervisor.',
    'say.sticker': 'The inspection sticker has run out.',
    'say.MANUAL_REVIEW': 'The robot could not see enough. Ask your supervisor to look at it before anyone uses it.',
    'say.MANUAL_REVIEW.parts': 'The robot could not see {x} well. Ask your supervisor to look at it before anyone uses it.',
    'say.AUTOMATED_PASS': 'The robot saw no damage. Your supervisor still checks and releases it.',
    'say.INSPECTING': 'The robot is looking at this ladder right now.',
    'was': 'In the round before: {x}',
    'ladder': 'Ladder {n}', 'ladder.tag': 'tag {id}', 'ladder.kind': 'Ladder',
    'kind.LEANING_SINGLE': 'Leaning ladder', 'kind.A_FRAME_STEPLADDER': 'Stepladder',
    'asc.Anlegeleiter': 'Leaning ladder', 'asc.Stehleiter': 'Stepladder', 'asc.Mehrzweckleiter': 'Multi-purpose ladder',
    'asc.Schiebeleiter': 'Extension ladder', 'asc.Podestleitern': 'Platform ladder', 'asc.Seilzugleiter': 'Rope ladder',
    'asc.Steckleiter': 'Sectional ladder', 'asc.Tritt': 'Step stool', 'asc.Sonstige': 'Ladder',
    'checked.at': 'checked {d} at {t}', 'open.FLAGGED': 'Not taken away yet', 'open.MANUAL_REVIEW': 'Not looked at yet',
    'list.summary': 'Last round: {d}, {t}.', 'list.count': 'The robot checked {n} ladders.', 'list.count1': 'The robot checked 1 ladder.',
    'list.bad': '{n} must not be used.', 'list.bad1': '1 must not be used.',
    'list.running': 'Round running since {t}.', 'list.empty': 'The robot has not found a ladder on this round yet.',
    'list.noround': 'There has been no round on this site yet. Ladders show up here as soon as the robot starts.',
    'back.ladders': 'Ladders', 'back.round': 'Round {t}', 'photo': "Robot's photo", 'photo.n': "Robot's photo, {i} of {n}",
    'photo.big': 'Show the photo bigger', 'photo.pick': 'Photo {i}', 'photo.none': 'No photo yet.',
    'act.took': 'I took it away', 'act.took.done': 'Taken away', 'act.seen': 'Done, supervisor knows', 'act.seen.done': 'Done',
    'act.show': 'Show on plan', 'act.report': 'Report to print', 'act.failed': 'That did not work. Please try again.',
    'over.time': 'This ladder over time', 'looked': 'What the robot looked at', 'sticker': 'Inspection sticker',
    'sticker.OVERDUE': 'run out', 'sticker.VALID': 'valid', 'sticker.OK': 'valid', 'sticker.MISSING': 'missing', 'sticker.UNREADABLE': 'not readable',
    'sticker.due': 'due {d}',
    'res.OK': 'OK', 'res.DEFECT': 'Damaged', 'res.UNKNOWN': 'Not sure', 'res.NOT_CHECKED': 'Check by hand', 'res.PENDING': 'Still coming',
    'g.holme': 'Side rails', 'g.sprossen': 'Rungs and steps', 'g.spreiz': 'Spreader', 'g.beschlag': 'Hinges and fittings',
    'g.fuesse': 'Feet', 'g.zubehoer': 'Extra parts', 'g.kennzeichnung': 'Label and instructions',
    'gs.holme': 'the side rails', 'gs.sprossen': 'the rungs', 'gs.spreiz': 'the spreader', 'gs.beschlag': 'the hinges',
    'gs.fuesse': 'the feet', 'gs.zubehoer': 'the extra parts', 'gs.kennzeichnung': 'the label', 'and': 'and',
    'robot.name': 'Robot dog', 'robot.sees': 'What the robot sees', 'robot.depth': 'Distance view',
    'robot.depth.cap': 'Colours show distance', 'robot.depth.near': 'Close', 'robot.depth.far': 'About 8 m away',
    'robot.cam.wait': 'Waiting for the camera …', 'robot.cam.big': 'Show the camera bigger', 'robot.depth.big': 'Show the distance view bigger',
    'robot.cam.note': 'Camera, {t}', 'robot.depth.note': 'Yellow is close, purple is far',
    'robot.none': 'The robot is not out right now.',
    'rs.base': 'At the start point', 'rs.return': 'Going back to the start point', 'rs.inspect': 'Looking at a ladder',
    'rs.round': 'On its round', 'rs.done': 'Round finished at {t}', 'rs.since': 'as of {t}',
    'robot.control': 'Control the robot', 'robot.off.rec': "This is a recording. The robot can't be controlled from here.",
    'robot.off': 'Robot control is off on this screen.',
    'robot.alert': 'Problem with the robot', 'robot.alert.ack': 'Seen',
    'c.goal': 'Send the robot somewhere', 'c.goal.sub': 'Tap the plan and drag towards where it should face',
    'c.goal.hint': 'Tap the plan where the robot should go. Drag to set the way it faces.',
    'c.block': 'Block an area', 'c.block.sub': 'Draw a line the robot must not cross',
    'c.block.hint': 'Tap points across the door, into both walls. Double-tap or Done to finish.',
    'c.unblock': 'Remove a no-go line', 'c.unblock.sub': 'Tap the line on the plan',
    'c.unblock.hint': 'Tap the no-go line you want to remove.', 'c.clear': 'Remove all no-go lines',
    'c.clear.confirm': 'Remove all no-go lines? The robot may then go anywhere.',
    'c.unblock.confirm': 'Remove no-go line {n}? The robot may then go through there.',
    'c.line.short': 'A line needs at least two points.', 'c.line.failed': 'The line was not saved.',
    'c.line.saved': 'No-go line saved.', 'c.line.removed': 'No-go line {n} removed.', 'c.lines.removed': 'All no-go lines removed.',
    'c.line.loose': 'Line {n} does not end at a wall. Draw it into the wall or the robot can get past.',
    'c.lines': '{n} no-go lines', 'c.lines1': '1 no-go line',
    'c.explore.start': 'Let it look around', 'c.explore.start.sub': 'The robot explores the site by itself',
    'c.explore.finish': 'Stop looking around', 'c.explore.pause': 'Pause', 'c.explore.resume': 'Carry on',
    'c.refused': 'Not possible right now', 'c.refused.exploring': 'The robot is looking around. Pause it first.',
    'c.refused.pausing': 'The robot is pausing. Wait a moment.', 'c.goal.failed': 'The goal was not sent.',
    'goal.SENT': 'Goal sent', 'goal.ACCEPTED': 'On its way', 'goal.SUCCEEDED': 'Arrived', 'goal.FAILED': "Can't get there", 'goal.CANCELED': 'Cancelled',
    'ex.STARTING': 'Starting …', 'ex.EXPLORING': 'Looking around', 'ex.PAUSING': 'Pausing …', 'ex.PAUSED': 'Paused',
    'ex.RESUMING': 'Carrying on …', 'ex.FINISHING': 'Stopping …', 'ex.MAPPED': 'Plan is done', 'ex.FAILED': 'That did not work',
    'h.intro': 'Every round on this site, newest first.', 'h.empty': 'There has been no round on this site yet.',
    'h.latest': 'Latest', 'h.running': 'Running', 'h.took': '{n} ladders checked in {m} min', 'h.took1': '1 ladder checked in {m} min',
    'h.none': 'No ladder checked', 'h.back': 'History', 'h.round.done': 'The robot came back to the start point.',
    'h.round.run': 'This round is running now.', 'h.ladders': 'Ladders in this round',
    'h.files': 'Downloads', 'h.f.ladders': 'Ladder list (spreadsheet)', 'h.f.checks': 'Checklists (spreadsheet)',
    'h.f.objects': 'Things found (spreadsheet)', 'h.f.all': 'All data (JSON)',
    'h.other': 'Other checklists', 'h.other.none': 'There are no other checklists for this round.',
    'h.person': '{n} points only a person checks', 'h.person.all': 'Only a person checks this list.',
    'h.found': 'What else the robot found', 'h.found.none': 'Nothing else found.', 'h.notfound': 'Not seen:',
    'h.nodetector': 'the robot cannot recognise this', 'h.confirmed': 'confirmed', 'h.unconfirmed': 'not sure',
    'h.minutes': 'min', 'today': 'Today', 'yesterday': 'Yesterday',
    'ans.ja': 'Yes', 'ans.nein': 'No', 'ans.offen': 'Open', 'ans.nicht_gefunden': 'Not seen', 'ans.kein_detektor': 'Not recognisable', 'ans.person': 'Person',
    'kind.fire_extinguisher': 'Fire extinguisher', 'kind.fire_hydrant': 'Hose cabinet', 'kind.fire_alarm': 'Fire alarm',
    'kind.first_aid_kit': 'First-aid kit', 'kind.first_aid_notice': 'First-aid notice', 'kind.escape_plan': 'Escape plan',
    'kind.escape_sign': 'Escape sign', 'kind.escape_route': 'Escape route', 'kind.emergency_light': 'Emergency light',
    'kind.gas_cylinder': 'Gas cylinder', 'kind.scaffold': 'Scaffold', 'kind.dust_extractor': 'Dust extractor', 'kind.person': 'Person',
    'act.sheet': 'Full inspection sheet', 'sheet.title': 'Inspection sheet for ladders and steps', 'sheet.of': 'Sheet {n} · inspections {a}–{b}',
    'sheet.item': 'Item', 'sheet.result': '8. Result', 'sheet.proposal': 'Take out (proposal)',
    'sheet.release': 'Result and release: qualified person only', 'sheet.pdf': 'This sheet as PDF', 'res.N_A': 'N/A',
    'v.done': 'Done', 'err.load': 'The server is not answering. Is the dashboard still running?', 'err.retry': 'Reload',
    'err.round': 'This round could not be loaded.', 'err.ladder': 'There is no data for this ladder.',
  },
};

function store(key, value) {
  try { if (value === undefined) return localStorage.getItem(key); localStorage.setItem(key, value); } catch (e) { return null; }
  return null;
}

// Same storage key as before, so people keep their choice. German unless they picked English.
let LANG = store('ultron-lang') === 'en' ? 'en' : 'de';

function t(key, vars) {
  let text = (I18N[LANG] && I18N[LANG][key]) ?? I18N.en[key] ?? key;
  for (const [k, v] of Object.entries(vars || {})) text = text.replace(`{${k}}`, v);
  return text;
}

// Static markup: data-i18n sets text, data-i18n-aria sets aria-label and title.
function applyI18n(root = document) {
  document.documentElement.lang = LANG;
  root.querySelectorAll('[data-i18n]').forEach(n => { n.textContent = t(n.dataset.i18n); });
  root.querySelectorAll('[data-i18n-aria]').forEach(n => { n.setAttribute('aria-label', t(n.dataset.i18nAria)); n.title = t(n.dataset.i18nAria); });
}

function setLang(lang) { LANG = lang === 'en' ? 'en' : 'de'; store('ultron-lang', LANG); applyI18n(); }

function currentTheme() {
  const set = document.documentElement.dataset.theme;
  if (set) return set;
  return window.matchMedia && matchMedia('(prefers-color-scheme: dark)').matches ? 'dark' : 'light';
}
(function restoreTheme() { const saved = store('ultron-theme'); if (saved === 'dark' || saved === 'light') document.documentElement.dataset.theme = saved; })();
function toggleTheme() {
  const next = currentTheme() === 'dark' ? 'light' : 'dark';
  document.documentElement.dataset.theme = next;
  store('ultron-theme', next);
}
