"""Ticket gate for late M2 planning results.

Editing B, unlocking the snapshot or cancelling an active preview replaces or
revokes the ticket. A result whose ticket no longer matches is always dropped,
even if the worker finished after the user's action.
"""
from copy import deepcopy

from mtc_common import canonical


class StalePlan(Exception):
    pass


class PlanGate:
    def __init__(self):
        self._issued = set()
        self.ticket = None
        self.reason = ''

    def issue(self, ticket):
        if (not isinstance(ticket, dict) or not isinstance(ticket.get('attempt_id'), str)
                or not ticket['attempt_id']):
            raise ValueError('invalid_ticket')
        if ticket['attempt_id'] in self._issued:
            raise ValueError('ticket_reused')
        self._issued.add(ticket['attempt_id'])
        self.ticket = deepcopy(ticket)
        self.reason = ''

    def revoke(self, reason='cancelled'):
        self.ticket = None
        self.reason = str(reason)

    def replace(self, ticket):
        """Editing B or acquiring a new lock is a new ticket, not an edit."""
        self.issue(ticket)

    def accept(self, ticket, result=None):
        if self.ticket is None:
            raise StalePlan(self.reason or 'revoked')
        if not isinstance(ticket, dict) or canonical(ticket) != canonical(self.ticket):
            raise StalePlan('ticket_changed')
        if not isinstance(result, dict) or not isinstance(result.get('ticket'), dict):
            raise StalePlan('missing_result_ticket')
        if canonical(result['ticket']) != canonical(self.ticket):
            raise StalePlan('result_ticket_mismatch')
        return result

    def current(self):
        return deepcopy(self.ticket)
