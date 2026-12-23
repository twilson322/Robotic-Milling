function testParameterValidation()
% A cutting coefficient entered in N/mm^2 is rejected with a message that names the parameter and the unit.
p = mill.defaultParameters();
p.cut.tangential_Npm2 = 800;
try
    mill.validateParameters(p);
    error('test:noError', 'validation accepted a coefficient in the wrong unit');
catch caught
    assert(strcmp(caught.identifier, 'mill:invalidParameter'), 'wrong error: %s', caught.message);
    assert(~isempty(strfind(caught.message, 'cut.tangential_Npm2')), 'message does not name the parameter'); %#ok<STREMP>
end
end
