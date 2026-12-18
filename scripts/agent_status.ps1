param(
    [switch]$WriteMarkdown,
    [string]$ManifestPath = '',
    [string]$OutputPath = ''
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (-not $ManifestPath) { $ManifestPath = Join-Path $root 'agents-status.json' }
if (-not $OutputPath) { $OutputPath = Join-Path $root 'AGENT_STATUS.md' }
if (-not (Test-Path -LiteralPath $ManifestPath)) {
    throw "Agent manifest not found: $ManifestPath"
}

function Invoke-Git {
    param([string[]]$GitArgs)
    $output = & git -C $root @GitArgs 2>$null
    if ($LASTEXITCODE -ne 0) { return @() }
    return @($output)
}

function Get-Worktrees {
    $result = @{}
    $path = $null
    foreach ($line in @(Invoke-Git @('worktree', 'list', '--porcelain'))) {
        if ($line -match '^worktree\s+(.+)$') {
            $path = $Matches[1]
        } elseif ($line -match '^branch\s+refs/heads/(.+)$' -and $path) {
            $result[$Matches[1]] = $path
        }
    }
    return $result
}

$manifest = Get-Content -Raw -Encoding UTF8 -LiteralPath $ManifestPath | ConvertFrom-Json
$worktrees = Get-Worktrees
$masterLine = @(Invoke-Git @('log', '-1', '--format=%h|%s', 'master'))[0]
if (-not $masterLine) { $masterLine = 'unknown|unknown' }
$masterShort = $masterLine.Split('|')[0]
$masterSubject = $masterLine.Substring($masterShort.Length + 1)
$mainStatus = @(Invoke-Git @('status', '--short'))
$mainDirty = @($mainStatus | Where-Object { $_ -and $_.Trim().Length -gt 0 }).Count

$rows = @()
$integrated = 0
$active = 0

foreach ($agent in $manifest.agents) {
    $id = [int]$agent.id
    $name = [string]$agent.name
    $task = [string]$agent.task
    $branch = if ($agent.PSObject.Properties.Name -contains 'branch') { [string]$agent.branch } else { '' }
    $notes = if ($agent.PSObject.Properties.Name -contains 'notes') { [string]$agent.notes } else { '' }
    $mode = if ($agent.PSObject.Properties.Name -contains 'mode') { [string]$agent.mode } else { 'worktree' }
    $manifestStatus = if ($agent.PSObject.Properties.Name -contains 'status') { [string]$agent.status } else { '' }

    $status = ''
    $commit = '-'
    $branchDisplay = $branch
    $dirty = 0
    $ahead = 0
    $worktreePath = ''

    if ($branch) {
        $branchExists = @(Invoke-Git @('show-ref', '--verify', "refs/heads/$branch")).Count -gt 0
        if (-not $branchExists) {
            $status = 'Branch saknas'
        } else {
            $headLine = @(Invoke-Git @('log', '-1', '--format=%h|%ci|%s', $branch))[0]
            if ($headLine) {
                $parts = $headLine.Split('|', 3)
                $commit = $parts[0] + ' ' + $parts[2]
            }

            & git -C $root merge-base --is-ancestor $branch master 2>$null
            $isMerged = ($LASTEXITCODE -eq 0)
            $aheadText = @(Invoke-Git @('rev-list', '--count', "master..$branch"))[0]
            if ($aheadText) { $ahead = [int]$aheadText }

            if ($worktrees.ContainsKey($branch)) {
                $worktreePath = $worktrees[$branch]
                if (Test-Path -LiteralPath $worktreePath) {
                    $wtStatus = & git -C $worktreePath status --short 2>$null
                    $dirty = @($wtStatus | Where-Object { $_ -and $_.Trim().Length -gt 0 }).Count
                }
            }

            if ($manifestStatus -eq 'active') {
                if ($dirty -gt 0 -or $ahead -gt 0) {
                    $status = 'Aktiv - ej integrerad'
                } else {
                    $status = 'Aktiv - vantar pa commit'
                }
                $active++
            } elseif ($isMerged) {
                $status = 'Klar - integrerad'
                $integrated++
            } else {
                if ($dirty -gt 0 -or $ahead -gt 0) {
                    $status = 'Aktiv - ej integrerad'
                } else {
                    $status = 'Aktiv - vantar pa commit'
                }
                $active++
            }
        }
    } else {
        if ($manifestStatus -eq 'done' -or $manifestStatus -eq 'klar') {
            $status = 'Klar - read-only'
            $integrated++
        } else {
            $status = 'Aktiv - read-only'
            $active++
        }
        $branchDisplay = '-'
    }

    $details = @()
    if ($dirty -gt 0) { $details += "$dirty andrade filer" }
    if ($ahead -gt 0) { $details += "$ahead commits fore master" }
    if ($notes) { $details += $notes }
    $detailsText = ($details -join ', ')

    $rows += [pscustomobject]@{
        ID = $id
        Agent = $name
        Uppgift = $task
        Status = $status
        Branch = $branchDisplay
        Commit = $commit
        Worktree = $(if ($worktreePath) { Split-Path -Leaf $worktreePath } else { '-' })
        Detaljer = $detailsText
    }
}

$rows = $rows | Sort-Object ID
$timestamp = Get-Date -Format 'yyyy-MM-dd HH:mm'
$summary = "{0} agenter: {1} klara/integrerade, {2} aktiva, {3} ovriga" -f $rows.Count, $integrated, $active, ($rows.Count - $integrated - $active)

Write-Output "Kinetra Dynamics - agentstatus ($timestamp)"
Write-Output ("Master: {0} {1} ({2} andrade filer i huvudkatalogen)" -f $masterShort, $masterSubject, $mainDirty)
Write-Output $summary
Write-Output ''
$rows | Select-Object ID, Agent, Status, Branch, Commit, Worktree, Detaljer | Format-Table -AutoSize -Wrap

if ($WriteMarkdown) {
    $md = New-Object System.Text.StringBuilder
    [void]$md.AppendLine('# Agentstatus')
    [void]$md.AppendLine('')
    [void]$md.AppendLine("Uppdaterad: $timestamp")
    [void]$md.AppendLine('')
    [void]$md.AppendLine("Master: ``$masterShort`` $masterSubject")
    [void]$md.AppendLine('')
    [void]$md.AppendLine($summary)
    [void]$md.AppendLine('')
    [void]$md.AppendLine('| # | Agent | Uppgift | Status | Branch | Senaste commit | Worktree | Detaljer |')
    [void]$md.AppendLine('|---:|---|---|---|---|---|---|---|')
    foreach ($row in $rows) {
        $cells = @($row.ID, $row.Agent, $row.Uppgift, $row.Status, $row.Branch, $row.Commit, $row.Worktree, $row.Detaljer) | ForEach-Object {
            ([string]$_).Replace('|', '/').Replace("`r", ' ').Replace("`n", ' ')
        }
        [void]$md.AppendLine('| ' + ($cells -join ' | ') + ' |')
    }
    [void]$md.AppendLine('')
    [void]$md.AppendLine('Genereras med `./scripts/agent_status.ps1 -WriteMarkdown`; manifestet finns i `agents-status.json`.')
    $utf8 = New-Object System.Text.UTF8Encoding($false)
    [System.IO.File]::WriteAllText($OutputPath, $md.ToString(), $utf8)
    Write-Output "Markdown skriven: $OutputPath"
}
