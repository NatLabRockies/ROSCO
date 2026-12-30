.. how_to_contribute_code:

How to contribute code to ROSCO
===============================

ROSCO is an open-source tool, thus we welcome users to submit additions or fixes to the code to make it better for everybody.
When adding new features to ROSCO, we strive to make them as generic as possible, so they can be applied to a variety of turbines.
We also hope that new features are also representative of methods in most OEM turbines.

Issues
------
If you have an issue with ROSCO, a bug to report, or a feature to request, please submit an issue on the GitHub repository.
This lets other users know about the issue.
If you are comfortable fixing the issue, please do so and submit a pull request.

Documentation
-------------
When you add or modify code, make sure to provide relevant documentation that explains the new code.
This should be done in code via comments and also in the Sphinx documentation if you add a new feature or capability.
Look at the .rst files in the :code:`docs` section of the repo or click on :code:`view source` on any of the doc pages to see some examples.

The best place to add documentation for your new feature is in an example of the new feature. 
We are planning to incorporate docstrings from the examples into these docs.

To build the documentation locally, first

.. code-block:: bash

    conda install -y cmake compilers sphinx sphinxcontrib-bibtex
    conda install -y sphinx_rtd_theme>=1.3

Then

.. code-block:: bash
    
    sphinx-build . ./_build/


Testing
-------
ROSCO tests its various features through the Examples.  
Ideally, each new feature would have an associated example. 
Most examples are set up to simply run the example and check for simulation failures.
Some good examples check that the functionality is occurring properly.

An automated testing procedure occurs through GitHub Actions; you can see the progress on the GitHub repo under the :code:`Actions` tab, `located here <https://github.com/NREL/ROSCO/actions>`_.
If any example fails, this information is passed on to GitHub and a red X will be shown next to the commit.
Otherwise, if all tests pass, a green check mark appears to signify the code changes are valid.

The tests run at these times:

- **Pull requests:** Linux, Windows, and macOS with Python 3.12. Pushing again to the same pull request cancels its older run.
- **Pushes to** ``main`` **and** ``develop``: Linux and Windows with Python 3.11 and 3.12, and macOS with Python 3.12.
- **Other branches:** pushes do not start a run. Open a (draft) pull request, or start one by hand from the :code:`Actions` tab (:code:`CI_rosco-compile`, then :code:`Run workflow`).

The PyPI wheels are also built for each pull request, on Linux and Windows. The macOS wheels are only built for pull requests into ``main``, for releases, and for runs started by hand.
Wheels are uploaded to PyPI when a GitHub release is published.

The examples that are covered are shown in :code:`ROSCO/rosco/test/test_examples.py`.
If you add an example to ROSCO, make sure to add a call to it in the :code:`run_examples.py` script as well.


Pull requests
-------------
Once you have added or modified code, submit a pull request via the GitHub interface.
This will automatically go through all of the tests in the repo to make sure everything is functioning properly.
The main developers of ROSCO will then merge in the request or provide feedback on how to improve the contribution.

Adding Inputs to ROSCO
----------------------

ROSCO controller
^^^^^^^^^^^^^^^^
- **Add control parameters to the registry:** See the `rosco_types.yaml <https://github.com/NREL/ROSCO/blob/main/rosco/controller/rosco_registry/rosco_types.yaml#L76>`_ file.
    - Any ``LocalVariables`` that you want to log are also in the registry: see `here <https://github.com/NREL/ROSCO/blob/main/rosco/controller/rosco_registry/rosco_types.yaml#L923>`_.
    - The convention is that ``LocalVariables`` update every timestep, whereas ``ControlParameters`` do not change.
- **Regenerate Fortran variable declarations and logging automatically:** Run the registry script to regenerate ``ROSCO_Types.f90`` and ``ROSCO_IO.f90``: `write_registry.py <https://github.com/NREL/ROSCO/blob/main/rosco/controller/rosco_registry/write_registry.py>`_.
- **Parse inputs in Fortran:** Update ``ReadSetParameters``: see `ReadSetParameters.f90 <https://github.com/NREL/ROSCO/blob/main/rosco/controller/src/ReadSetParameters.f90#L346>`_.

ROSCO toolbox
^^^^^^^^^^^^^
- **Add to the DISCON schema:** Update `toolbox_schema.yaml <https://github.com/NREL/ROSCO/blob/main/rosco/toolbox/inputs/toolbox_schema.yaml#L545>`_.
- **Add to the DISCON file writer:** Update `utilities.py <https://github.com/NREL/ROSCO/blob/main/rosco/toolbox/utilities.py#L43>`_.

Update DISCON inputs
^^^^^^^^^^^^^^^^^^^^
- See the script: `update_rosco_discons.py <https://github.com/NREL/ROSCO/blob/main/Examples/Test_Cases/update_rosco_discons.py>`_

Updating the ROSCO API (Changing Input Files)
---------------------------------------------
Any API changes should result in the following changes:

1. Update to the `rosco schema <https://github.com/NREL/ROSCO/blob/7deb583d4acbacc068bad28e2228f7d257a7cd7c/rosco/toolbox/inputs/toolbox_schema.yaml#L545>`_.
2. Update to `DISCON writer <https://github.com/NREL/ROSCO/blob/7deb583d4acbacc068bad28e2228f7d257a7cd7c/rosco/toolbox/utilities.py#L43>`_.  You can use the `input_descriptions` dictionary to streamline the process.
3. `Document API changes here <https://github.com/NREL/ROSCO/blob/main/docs/source/api_change.rst>`_
4. Update to the `rosco registry <https://github.com/NREL/ROSCO/blob/7deb583d4acbacc068bad28e2228f7d257a7cd7c/rosco/controller/rosco_registry/rosco_types.yaml#L76>`_, which `regenerates the ROSCO_IO using this script <https://github.com/NREL/ROSCO/blob/main/rosco/controller/rosco_registry/write_registry.py>`_.


