class SearchState(object):
    TERMINAL = ('FOUND', 'REJECTED')

    def __init__(self, views):
        if not views:
            raise ValueError('at least one search view is required')
        self.views = list(views)
        self.index = -1
        self.state = 'IDLE'
        self.detail = ''

    @property
    def terminal(self):
        return self.state in self.TERMINAL

    @property
    def current_view(self):
        if self.index < 0 or self.index >= len(self.views):
            return None
        return self.views[self.index]

    def start(self):
        if self.state != 'IDLE':
            return False
        self.index = 0
        self.state = 'SEARCHING'
        self.detail = 'view_started'
        return True

    def next_view(self):
        if self.state != 'SEARCHING':
            return False
        if self.index + 1 >= len(self.views):
            self.state = 'REJECTED'
            self.detail = 'search_exhausted'
            return False
        self.index += 1
        self.detail = 'view_started'
        return True

    def accept(self, detail):
        if self.terminal or self.state != 'SEARCHING':
            return False
        self.state = 'FOUND'
        self.detail = detail
        return True

    def fail(self, detail):
        if self.terminal:
            return False
        self.state = 'REJECTED'
        self.detail = detail
        return True
