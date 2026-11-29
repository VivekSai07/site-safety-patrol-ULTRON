import unittest
from ultron.inspection_workflow.evaluation import compare


class ComponentEvaluationTests(unittest.TestCase):
    def test_more_observations_and_more_oks_are_not_reported_as_accuracy(self):
        baseline={'checklist':{'holme.verformung':'UNKNOWN'}}
        candidate={'checklist':{'holme.verformung':'OK','fuesse.abnutzung':'UNKNOWN','spreiz.beschaedigung':'UNKNOWN'},'criterion_details':{
            'holme.verformung':{'observation':'Visible rail appears straight','coverage':'PARTIAL','missing_evidence':['Back side']},
            'fuesse.abnutzung':{'visible_part':'NO_DEFECT_SEEN'},'spreiz.beschaedigung':{'visible_part':'NOT_VISIBLE'}}}
        result=compare(baseline,candidate)
        self.assertEqual(result['open_partial_without_finding'],['fuesse.abnutzung'])
        self.assertEqual(result['open_not_captured'],['spreiz.beschaedigung'])
        self.assertIsNone(result['accuracy'])
        self.assertEqual(result['newly_resolved'],['holme.verformung'])
        self.assertEqual(result['useful_observations'],1)
        self.assertEqual(result['rows_with_actionable_gaps'],1)

    def test_false_ok_and_unresolved_defect_are_distinct(self):
        candidate={'checklist':{'holme.verformung':'OK','sprossen.beschaedigung':'UNKNOWN'}}
        labels={'reviewer':'qualified teammate','rows':{
            'holme.verformung':{'expected_state':'DEFECT','answerable':True},
            'sprossen.beschaedigung':{'expected_state':'DEFECT','answerable':True}}}
        result=compare({},candidate,labels)
        self.assertEqual(result['accuracy']['false_ok'],['holme.verformung'])
        self.assertEqual(result['accuracy']['unresolved_defects'],['sprossen.beschaedigung'])
        self.assertEqual(result['accuracy']['defect_recall'],0.)
