def pytest_configure(config):
    config.addinivalue_line("markers", "slow: end-to-end runs against the simulated car (~10 s each)")
