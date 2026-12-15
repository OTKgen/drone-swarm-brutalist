--!nonstrict
-- lib.lua - mini-framework de teste (sem dependencias).
local T = { passed = 0, failed = 0, fails = {} }

function T.check(name, cond, detail)
	if cond then
		T.passed += 1
	else
		T.failed += 1
		table.insert(T.fails, name .. (detail and (" :: " .. detail) or ""))
	end
end

function T.near(name, a, b, tol)
	local ok = math.abs(a - b) <= (tol or 1e-9)
	T.check(name, ok, string.format("%.9g vs %.9g", a, b))
	return ok
end

function T.near_vec(name, a, b, tol)
	local ok = true
	for k = 1, 3 do
		if math.abs(a[k] - b[k]) > (tol or 1e-9) then
			ok = false
		end
	end
	T.check(name, ok, string.format("{%.6g,%.6g,%.6g} vs {%.6g,%.6g,%.6g}", a[1], a[2], a[3], b[1], b[2], b[3]))
	return ok
end

function T.report(title)
	print(string.format("%s: %d ok, %d falhas", title, T.passed, T.failed))
	for i, f in ipairs(T.fails) do
		if i <= 15 then
			print("  FALHA " .. f)
		end
	end
	return T.failed == 0
end

return T
